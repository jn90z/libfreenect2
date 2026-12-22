#include "component_finder/keyframe_archive.h"
#include <iostream>

using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
template<class F> static void rejected(F f,const char *msg){
  bool ok=false;try{f();}catch(const std::exception&){ok=true;}check(ok,msg);
}
struct Temp {
  std::filesystem::path path;
  Temp(){
    path=std::filesystem::temp_directory_path()/("cf-archive-test-"+std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count()));
    if(!std::filesystem::create_directory(path))throw std::runtime_error("Test temp folder collision");
  }
  ~Temp(){std::error_code ec;std::filesystem::remove_all(path,ec);}
};
static RegisteredFrame frame(uint64_t i){
  RegisteredFrame f;f.identity={i,i*1000,uint32_t(i),uint32_t(i+2),3,4};
  f.depth_mm.assign(live_pixels,1000);f.rgb.assign(live_pixels,0x12ff0000);
  const uint32_t nan_bits=0x7fc12345u;std::memcpy(&f.depth_mm[0],&nan_bits,4);
  f.depth_mm[1]=-0.0f;return f;
}
static LiveScanWorker::Detect detector(){
  return [calls=0](const auto&,const auto&,const auto&,const auto&)mutable{
    ++calls;if(calls==2)return std::vector<MarkerObservation>{};
    const double x=calls==3?.6:0;
    return std::vector<MarkerObservation>{{10,{x,0,1}},{11,{x+.1,0,1}},{12,{x,-.1,1}}};
  };
}
int main(){
  try{
    check(archiveCrc(std::string("123456789"))==0xcbf43926u,"standard CRC32");
    const auto original=frame(1);auto encoded=encodeKeyframe(original);
    check(encoded.size()==keyframe_bytes&&encodeKeyframe(decodeKeyframe(encoded))==encoded,"lossless binary frame round trip");
    encoded[48]^=1;rejected([&]{decodeKeyframe(encoded);},"CRC rejects corruption");
    encoded.pop_back();rejected([&]{decodeKeyframe(encoded);},"short frame rejected");
    Temp temp;
    FixtureProfile fixture{"test",1,{20,20,10,100,100,1,5,100,2,2,.75},0,
      {{10,0,0,10},{11,100,0,10},{12,0,100,10}}};
    CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
    auto path=temp.path/"capture";
    KeyframeWriter archive(path,fixture,camera,3);
    rejected([&]{KeyframeReader incomplete(path);},"unfinalized archive rejected");
    LiveScanWorker live(fixture,camera,detector(),1000,[&](const auto &f){archive.append(f);},3);
    for(uint64_t i=1;i<=3;++i)check(live.submitWait(frame(i)),"submit archived frame");
    live.finish();
    check(live.snapshot().limit_reached&&live.snapshot().processed==3&&archive.count()==3,"exact archive limit");
    check(!live.submit(frame(4)),"limit ends admission");
    archive.finalize("top","archive_limit");
    rejected([&]{archive.append(frame(4));},"finalized archive immutable");
    rejected([&]{KeyframeWriter existing(path,fixture,camera,3);},"no overwrite");
    KeyframeReader reader(path);
    check(reader.count()==3&&reader.reason()=="archive_limit"&&reader.camera().fx==400,"profile and stop reason");
    LiveScanWorker replay(reader.fixture(),reader.camera(),detector(),1000);
    rejected([&]{reader.reread(1,0,1);},"reread forbidden before ordered validation");
    uint32_t first_crc=0;
    while(reader.hasNext()){
      auto f=reader.next();
      if(f.identity.index==1)first_crc=reader.lastFrameCrc();
      check(replay.submitWait(std::move(f)),"ordered replay admission");
    }
    check(encodeKeyframe(reader.reread(1,first_crc,1))==encodeKeyframe(frame(1)),"verified selected reread");
    rejected([&]{reader.reread(1,first_crc^1,1);},"changed selected checksum rejected");
    rejected([&]{reader.reread(1,first_crc,2);},"changed selected identity rejected");
    // Even a valid replacement with recomputed CRC cannot reuse old pose metadata.
    auto replacement=frame(1);replacement.rgb[10]=0;
    const auto changed=encodeKeyframe(replacement);
    {std::ofstream out(path/keyframeName(1),std::ios::binary|std::ios::trunc);
     out.write(reinterpret_cast<const char*>(changed.data()),std::streamsize(changed.size()));}
    rejected([&]{reader.reread(1,first_crc,1);},"valid modified frame rejected");

    replay.finish();
    check(replay.snapshot().processed==3&&replay.snapshot().pose_rejected==1&&replay.snapshot().superseded==0,"replay every saved frame");
    std::ostringstream ca,cb,pa,pb;
    check(writeCoverageCsv(ca,live.session())&&writeCoverageCsv(cb,replay.session())&&ca.str()==cb.str(),"live/replay coverage parity");
    check(writeRegisteredPly(pa,live.session())&&writeRegisteredPly(pb,replay.session())&&pa.str()==pb.str(),"live/replay geometry parity");
    check(live.events().size()==replay.events().size()&&live.events()[2].tracking.state==replay.events()[2].tracking.state,"live/replay tracking parity");
    // Corrupt a saved payload and verify the reader fails closed.
    {std::fstream io(path/keyframeName(2),std::ios::binary|std::ios::in|std::ios::out);
     io.seekg(100);char c=0;io.get(c);io.seekp(100);io.put(char(c^1));}
    KeyframeReader corrupt(path);corrupt.next();
    rejected([&]{corrupt.next();},"corrupt stored frame rejected");
    check(!corrupt.hasNext(),"reader poisoned after failure");
    {std::ofstream io(path/"camera.cfcamera",std::ios::binary|std::ios::app);io<<"\n";}
    rejected([&]{KeyframeReader altered(path);},"profile checksum mismatch");
    LiveScanWorker failing(fixture,camera,detector(),1000,[](const auto &){throw std::runtime_error("Injected write failure");});
    failing.submit(frame(1));
    rejected([&]{failing.finish();},"archive failure propagates");
    check(failing.session().acceptedFrames()==0,"archive failure cannot update geometry");
    std::cout<<"Keyframe archive lossless round trip, corruption, limit and replay parity tests passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
