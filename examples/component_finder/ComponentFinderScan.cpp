// First real-data scan-session entry point: deterministic offline processing of
// captured Kinect PLY frames. The same Session API will serve the live adapter.
// No user data is uploaded; no network or heavyweight reconstruction dependency.
#include "scan_io.h"
#include "hardware_report.h"
#include <chrono>
#include <charconv>
#include <iostream>
#include <future>
namespace {
using namespace component_finder::scan;
int run(const std::vector<std::filesystem::path> &args){
  if(args.size()==1&&args[0]=="--hardware"){reportHardware(std::cout);return 0;}
  if(args.size()==1&&args[0]=="--help"){
    std::cout<<"ComponentFinderScan <fixture-manifest.cfscan> <new-output-folder> [--max-voxels N] [--prefetch]\nComponentFinderScan --hardware\n"
      <<"Local Kinect PLY registration and planar coverage; not a complete 3D reconstruction.\n";return 0;
  }
  if(args.size()<2){std::cerr<<"Use --help for usage.\n";return 2;}
  try{
    size_t budget=max_voxels;bool prefetch=false,budget_set=false;
    for(size_t i=2;i<args.size();++i){
      if(args[i]=="--prefetch"&&!prefetch){prefetch=true;continue;}
      if(args[i]!="--max-voxels"||budget_set||i+1==args.size())throw std::runtime_error("Invalid or duplicate option");
      budget_set=true;
      const auto n=args[++i].u8string();const auto result=std::from_chars(n.data(),n.data()+n.size(),budget);
      if(result.ec!=std::errc{}||result.ptr!=n.data()+n.size()||!budget||budget>max_voxels)
        throw std::runtime_error("Invalid voxel budget (1-1000000)");
    }
    using Clock=std::chrono::steady_clock;
    const auto milliseconds=[](Clock::duration t){return std::chrono::duration<double,std::milli>(t).count();};
    std::ostringstream performance;performance.imbue(std::locale::classic());performance<<"frame,input_points,roi_points,read_ms,register_ms,retained_voxels,cloud_limited\n";
    size_t index=0;
    std::ifstream config(args[0],std::ios::binary);
    if(!config)throw std::runtime_error("Cannot read scan manifest");
    auto manifest=readManifest(config,args[0].parent_path());Session session(manifest.fixture,budget);
    for(const auto &event:manifest.pose_events)
      if(!event.result.pose)std::cout<<"Input "<<event.input_index<<": pose "<<trackingName(event.result.state)<<"; not integrated.\n";
    struct DecodedFrame { std::filesystem::path path;std::vector<Sample> points;double read_ms; };
    const auto decode=[&](size_t i){
      const auto &f=manifest.frames.at(i);
      const auto path=f.path.is_absolute()?f.path:args[0].parent_path()/f.path;
      std::ifstream input(path,std::ios::binary);
      if(!input)throw std::runtime_error("Cannot read frame: "+path.u8string());
      const auto start=Clock::now();
      auto points=readViewerPly(input);
      return DecodedFrame{path,std::move(points),milliseconds(Clock::now()-start)};
    };
    // At most one outstanding decode. Registration retains exclusive ownership
    // of Session, input order is stable, and evidence frames are never dropped.
    // Future exceptions propagate before any output directory is created.
    std::future<DecodedFrame> pending;
    if(prefetch)pending=std::async(std::launch::async,decode,size_t(0));
    for(size_t i=0;i<manifest.frames.size();++i){
      auto frame=prefetch?pending.get():decode(i);
      if(prefetch&&i+1<manifest.frames.size())
        pending=std::async(std::launch::async,decode,i+1);
      const auto &f=manifest.frames[i];
      const auto decoded=Clock::now();
      const auto accepted=session.addFrame(frame.points,f.anchors,f.view_id);
      const auto end=Clock::now();
      performance<<++index<<','<<frame.points.size()<<','<<accepted<<','<<frame.read_ms<<','<<milliseconds(end-decoded)<<','<<session.cloud().size()<<','<<(session.cloudLimited()?1:0)<<'\n';
      const auto c=session.coverage();
      std::cout<<"Frame "<<frame.path.filename().u8string()<<": "<<accepted<<" ROI samples; planar coverage "
        <<100*c.observedFraction()<<"%, multi-view "<<100*c.reviewedFraction()<<"%\n";
    }
    if(!session.acceptedFrames())throw std::runtime_error("No measured points within fixture ROI");
    // Create a fresh destination only after all inputs have been validated.
    // Never overwrite an existing project or source scan.
    if(!std::filesystem::create_directory(args[1]))throw std::runtime_error("Output folder already exists");
    const auto write=[&](const char *name,auto emit){
      std::ofstream out(args[1]/name,std::ios::binary);
      if(!out||!emit(out))throw std::runtime_error(std::string("Cannot write ")+name);
      out.close();if(!out)throw std::runtime_error(std::string("Cannot finish ")+name);
    };
    write("coverage.csv",[&](auto &out){return writeCoverageCsv(out,session);});
    write("coverage.bmp",[&](auto &out){return writeCoverageBmp(out,session);});
    write("registered.ply",[&](auto &out){return writeRegisteredPly(out,session);});
    write("performance.csv",[&](auto &out){out<<performance.str();return bool(out);});
    if(!manifest.pose_events.empty())write("pose_events.csv",[&](auto &out){return writePoseEvents(out,manifest);});
    if(manifest.profile)write("fixture.cffixture",[&](auto &out){return writeFixtureProfile(out,*manifest.profile);});
    // Summary last: its presence means the prior output writes succeeded.
    write("summary.json",[&](auto &out){return writeSummary(out,session,manifest.side,manifest.profile?&*manifest.profile:nullptr);});
    std::cout<<"Local outputs saved. A coverage target is not proof of complete geometry or BOM.\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
}
#ifdef _WIN32
// Use wide command-line paths on Windows; the native CRT narrow argv is lossy.
int wmain(int argc,wchar_t **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#else
int main(int argc,char **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#endif
