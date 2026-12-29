// Experimental native continuous scan CLI. No viewer process, GUI or network.
// Capture/registration and analysis have distinct ownership; candidate drops
// are accounted for. This prototype saves only observed geometry on stop.
#include "live_scan.h"
#include "keyframe_archive.h"
#include "aruco_observer.h"
#include "../frame_view.h"
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/registration.h>
#include <charconv>
#include <csignal>
#include <cstring>
#include <iostream>

namespace {
using namespace component_finder::scan;
using namespace libfreenect2;
using Clock=std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted=0;
void interrupt(int){interrupted=1;}
struct Options {
  unsigned seconds=60,hz=5,archive_mib=2048;
  size_t voxels=max_voxels;
  std::string serial,side="top",backend="cpu";
};
unsigned number(const std::string &s,unsigned min,unsigned max){
  unsigned v=0;const auto r=std::from_chars(s.data(),s.data()+s.size(),v);
  if(r.ec!=std::errc{}||r.ptr!=s.data()+s.size()||v<min||v>max)
    throw std::runtime_error("Invalid numeric option");
  return v;
}
Options options(const std::vector<std::filesystem::path> &a){
  Options o;std::vector<std::string> seen;
  for(size_t i=2;i<a.size();i+=2){
    if(i+1>=a.size())throw std::runtime_error("Missing option value");
    const auto key=a[i].u8string(),value=a[i+1].u8string();
    if(std::find(seen.begin(),seen.end(),key)!=seen.end())throw std::runtime_error("Duplicate option");
    seen.push_back(key);
    if(key=="--seconds")o.seconds=number(value,1,600);
    else if(key=="--hz")o.hz=number(value,1,10);
    else if(key=="--archive-mib")o.archive_mib=number(value,16,16384);
    else if(key=="--max-voxels")o.voxels=number(value,1,unsigned(max_voxels));
    else if(key=="--serial")o.serial=value;
    else if(key=="--side"&&(value=="top"||value=="bottom"))o.side=value;
    else if(key=="--backend"&&(value=="cpu"||value=="cl"||value=="clkde"||value=="cuda"||value=="cudakde"))o.backend=value;
    else throw std::runtime_error("Unknown or invalid option: "+key);
  }
  return o;
}
struct DeviceGuard {
  Freenect2Device *device;bool started=false;
  ~DeviceGuard(){shutdown();}
  void shutdown(){
    if(device){if(started)device->stop();device->close();device=nullptr;}
  }
};
bool validInput(const Frame *f,size_t w,size_t h,bool color){
  return f&&f->data&&!f->status&&f->width==w&&f->height==h&&f->bytes_per_pixel==4&&
    (color?(f->format==Frame::BGRX||f->format==Frame::RGBX):f->format==Frame::Float);
}
int run(const std::vector<std::filesystem::path> &args){
  if(args.size()==1&&args[0]=="--help"){
    std::cout<<"ComponentFinderLive <fixture.cffixture> <new-output-folder> [--seconds 1..600] [--hz 1..10]\n"
      <<"  [--serial ID] [--side top|bottom] [--backend cpu|cl|clkde|cuda|cudakde] [--max-voxels N] [--archive-mib 16..16384]\n"
      <<"Experimental continuous observed-cloud scan; Ctrl+C stops and saves usable evidence.\n";return 0;
  }
  if(args.size()<2){std::cerr<<"Use --help for usage.\n";return 2;}
  try{
    const auto opt=options(args);
    if(std::filesystem::exists(args[1]))throw std::runtime_error("Output folder already exists");
    std::ifstream fixture_file(args[0],std::ios::binary);
    const auto fixture=readFixtureProfile(fixture_file);
    if(fixture.markers.size()<3)throw std::runtime_error("Measured marker layout required");

    if(std::signal(SIGINT,interrupt)==SIG_ERR)throw std::runtime_error("Cannot install stop handler");
    // Listener must outlive the device/context. Driver pending-set buffering
    // and analysis pending-frame buffering are separate, both bounded.
    SyncMultiFrameListener listener(Frame::Color|Frame::Depth,SyncMultiFrameListener::Buffering::OnePendingSet);
    Freenect2 context;
    const int count=context.enumerateDevices();
    if(count<=0)throw std::runtime_error("No Kinect v2 found");
    if(opt.serial.empty()&&count!=1)throw std::runtime_error("Multiple devices; specify --serial");
    const auto serial=opt.serial.empty()?context.getDeviceSerialNumber(0):opt.serial;
    std::string active=opt.backend;
    std::unique_ptr<PacketPipeline> pipeline;
    try{pipeline.reset(createPacketPipeline(active));}
    catch(const std::bad_alloc&){throw;}
    catch(const std::exception&){if(active=="cpu")throw;}
    if((!pipeline||!pipeline->good())&&active!="cpu"){
      std::cerr<<"Requested backend unavailable; falling back to CPU.\n";
      active="cpu";pipeline.reset(createPacketPipeline(active));
    }
    if(!pipeline||!pipeline->good())throw std::runtime_error("Depth backend unavailable");
    if(interrupted)return 1;
    auto *device=context.openDevice(serial,pipeline.release());
    if(!device)throw std::runtime_error("Cannot open Kinect");
    DeviceGuard guard{device};
    device->setColorFrameListener(&listener);device->setIrAndDepthFrameListener(&listener);
    if(!device->start())throw std::runtime_error("Cannot start Kinect");
    guard.started=true;
    const auto ir=device->getIrCameraParams();const auto color=device->getColorCameraParams();
    CameraProfile camera;camera.sensor_id=serial;camera.fx=ir.fx;camera.fy=ir.fy;
    camera.cx=ir.cx;camera.cy=ir.cy;camera.distortion={ir.k1,ir.k2,ir.p1,ir.p2,ir.k3};
    if(!validLiveCamera(camera))throw std::runtime_error("Invalid factory rectified camera profile");
    Registration registration(ir,color);
    Frame undistorted(live_width,live_height,4,nullptr,Frame::Float),
          registered(live_width,live_height,4,nullptr,Frame::BGRX),
          bigdepth(1920,1082,4,nullptr,Frame::Float);
    std::vector<int> color_map(live_pixels);
    // The archive lives independently from derived preview outputs. If
    // capture/analysis fails, no completion marker is written.
    if(!std::filesystem::create_directory(args[1]))throw std::runtime_error("Output folder already exists");
    const auto free_bytes=std::filesystem::space(args[1]).available;
    if(free_bytes==std::uintmax_t(-1)||free_bytes<archive_free_reserve+keyframe_bytes)
      throw std::runtime_error("Insufficient free disk space for scan evidence");
    const size_t keyframe_limit=size_t(std::min<uint64_t>({max_live_submissions,
      uint64_t(opt.archive_mib)*1024*1024/keyframe_bytes,
      (free_bytes-archive_free_reserve)/keyframe_bytes}));
    KeyframeWriter archive(args[1]/"evidence",fixture,camera,keyframe_limit);
    LiveScanWorker worker(fixture,camera,detectFixtureMarkers,opt.voxels,
      [&](const RegisteredFrame &f){archive.append(f);},keyframe_limit);
    const auto start=Clock::now(),deadline=start+std::chrono::seconds(opt.seconds);
    const auto interval=std::chrono::microseconds((1000000+opt.hz-1)/opt.hz);
    auto last_good=start,next_candidate=start,next_report=start;
    size_t received=0,invalid=0,rate_skipped=0,admission_skipped=0;
    std::string stop_reason="duration";
    std::cout<<"Scanning "<<serial<<" ("<<active<<"), max "<<opt.hz<<" candidate frames/s. Ctrl+C to stop.\n";
    while(!interrupted&&Clock::now()<deadline){
      const auto before=worker.snapshot();
      if(before.failed){stop_reason="worker_failure";break;}
      if(before.limit_reached){stop_reason="archive_limit";break;}
      FrameMap frames;
      if(!listener.waitForNewFrame(frames,100)){
        if(Clock::now()-last_good>=std::chrono::seconds(5)){stop_reason="capture_timeout";break;}
        continue;
      }
      struct Release {SyncMultiFrameListener &listener;FrameMap &frames;~Release(){listener.release(frames);}} release{listener,frames};
      const auto now=Clock::now();
      ++received;
      const auto c=frames.find(Frame::Color),d=frames.find(Frame::Depth);
      if(c==frames.end()||d==frames.end()||!validInput(c->second,1920,1080,true)||!validInput(d->second,512,424,false)){
        ++invalid;
        if(now-last_good>=std::chrono::seconds(5)){stop_reason="capture_timeout";break;}
        continue;
      }
      last_good=now;
      if(interrupted||now>=deadline){++rate_skipped;break;}
      if(now<next_candidate){++rate_skipped;continue;}
      next_candidate=now+interval;
      registration.apply(c->second,d->second,&undistorted,&registered,true,&bigdepth,color_map.data());
      kinect_viewer::Image image;
      if(!kinect_viewer::convertFrame(registered,Frame::Color,image,true))
        throw std::runtime_error("Registered image conversion failed");
      RegisteredFrame frame;
      frame.identity={received,uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(now-start).count()),
        c->second->sequence,d->second->sequence,c->second->timestamp,d->second->timestamp};
      frame.depth_mm.resize(live_pixels);
      std::memcpy(frame.depth_mm.data(),undistorted.data,live_pixels*sizeof(float));
      frame.rgb=std::move(image.pixels);
      if(!worker.submit(std::move(frame))){++admission_skipped;stop_reason=worker.snapshot().limit_reached?"archive_limit":"worker_failure";break;}
      if(now>=next_report){
        const auto s=worker.snapshot();
        std::cout<<"Last analyzed tracking "<<trackingName(s.tracking)<<"; coverage "<<100*s.coverage.observedFraction()
          <<"%; multi-view "<<100*s.coverage.reviewedFraction()<<"%; voxels "<<s.retained_voxels
          <<"; superseded "<<s.superseded<<"; archived "<<s.processed<<'/'<<keyframe_limit<<'\n';
        next_report=now+std::chrono::seconds(1);
      }
    }
    if(interrupted&&stop_reason=="duration")stop_reason="operator_stop";
    guard.shutdown(); // no USB work while exporting; callbacks are drained
    worker.finish(); // throws on worker failure; never export a misleading successful summary
    const auto status=worker.snapshot();
    const auto &session=worker.session();
    if(status.limit_reached&&stop_reason=="duration")stop_reason="archive_limit";
    if(archive.count()!=status.processed)throw std::runtime_error("Archive/worker frame count mismatch");
    archive.finalize(opt.side,stop_reason);
    const auto write=[&](const char *name,auto emit){
      std::ofstream out(args[1]/name,std::ios::binary);
      if(!out||!emit(out))throw std::runtime_error(std::string("Cannot write ")+name);
      out.close();if(!out)throw std::runtime_error(std::string("Cannot finish ")+name);
    };
    write("camera.cfcamera",[&](auto &out){return writeCameraProfile(out,camera);});
    write("fixture.cffixture",[&](auto &out){return writeFixtureProfile(out,fixture);});
    write("coverage.csv",[&](auto &out){return writeCoverageCsv(out,session);});
    write("coverage.bmp",[&](auto &out){return writeCoverageBmp(out,session);});
    write("registered.ply",[&](auto &out){return writeRegisteredPly(out,session);});
    write("live_frames.csv",[&](auto &out){
      out.imbue(std::locale::classic());out<<std::setprecision(8);
      out<<"frame_index,host_us,color_sequence,depth_sequence,color_ticks,depth_ticks,marker_count,state,view_id,rms_mm,max_error_mm,roi_points,analysis_ms,used_markers,excluded_marker_id,excluded_error_mm\n";
      for(const auto &e:worker.events()){
        const auto &id=e.identity;
        out<<id.index<<','<<id.host_us<<','<<id.color_sequence<<','<<id.depth_sequence<<','<<id.color_ticks<<','<<id.depth_ticks
           <<','<<e.markers<<','<<trackingName(e.tracking.state)<<',';
        if(e.tracking.pose)out<<e.tracking.view_id<<','<<e.tracking.pose->rms_mm<<','<<e.tracking.pose->max_error_mm;
        else out<<",,";
        out<<','<<e.roi_points<<','<<e.analysis_ms;
        writeMarkerPoseAudit(out,e.tracking.pose);out<<'\n';
      }
      return bool(out);
    });
    write("live_stats.json",[&](auto &out){
      out.imbue(std::locale::classic());
      out<<"{\n  \"schema\": 1,\n  \"stop_reason\": \""<<stop_reason<<"\",\n  \"backend\": \""<<active
        <<"\",\n  \"received_sets\": "<<received<<",\n  \"invalid_sets\": "<<invalid
        <<",\n  \"rate_skipped_sets\": "<<rate_skipped<<",\n  \"admission_skipped_sets\": "<<admission_skipped<<",\n  \"submitted\": "<<status.submitted
        <<",\n  \"superseded\": "<<status.superseded<<",\n  \"processed\": "<<status.processed
        <<",\n  \"abandoned_candidates\": "<<status.abandoned
        <<",\n  \"archived_frames\": "<<archive.count()<<",\n  \"archive_payload_bytes\": "<<uint64_t(archive.count())*keyframe_bytes
        <<",\n  \"pose_rejected\": "<<status.pose_rejected<<",\n  \"integrated_frames\": "<<status.integrated_frames<<"\n}\n";
      return bool(out);
    });
    write("summary.json",[&](auto &out){return writeSummary(out,session,opt.side,&fixture);});
    std::cout<<"Stopped ("<<stop_reason<<"). "<<status.integrated_frames<<" integrated frames; geometry remains incomplete.\n";
    return stop_reason=="capture_timeout"||!status.integrated_frames?1:0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
}
#ifdef _WIN32
int wmain(int argc,wchar_t **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#else
int main(int argc,char **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#endif
