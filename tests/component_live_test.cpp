#include "component_finder/live_scan.h"
#include <future>
#include <iostream>

using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
static RegisteredFrame frame(uint64_t index){
  RegisteredFrame f;f.identity={index,index*1000,uint32_t(index),uint32_t(index),1,2};
  f.depth_mm.assign(live_pixels,1000);f.rgb.assign(live_pixels,0x00ff0000);return f;
}
static void waitProcessed(const LiveScanWorker &w,size_t n){
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
  while(w.snapshot().processed<n&&!w.snapshot().failed&&std::chrono::steady_clock::now()<deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  check(w.snapshot().processed==n,"worker processing timeout");
}
static std::vector<MarkerObservation> markers(double x){
  return {{10,{x,0,1}},{11,{x+.1,0,1}},{12,{x,-.1,1}}};
}
int main(){
  try{
    FixtureProfile fixture{"test",1,{20,20,10,100,100,1,5,100,2,2,.75},0,
      {{10,0,0,10},{11,100,0,10},{12,0,100,10}}};
    CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
    auto image=frame(1);auto points=sampleRectifiedKinect(camera,image);
    check(points.size()==live_pixels&&points.front().rgb[0]==255&&grayImage(image)[0]==77,"registered point and gray format");
    check(std::abs(points.front().position.x-float((.5-256)*(1.0f/400)*1.0f))<1e-10,"driver half-pixel math");
    image.depth_mm[0]=0;check(sampleRectifiedKinect(camera,image).size()==live_pixels-1,"invalid depth omitted");
    unsigned calls=0;
    LiveScanWorker worker(fixture,camera,[&](const auto&,const auto&,const auto&,const auto&){
      ++calls;return calls==2?std::vector<MarkerObservation>{}:markers(calls==3?.6:0);
    },1000);
    check(worker.submit(frame(1)),"submit first");waitProcessed(worker,1);
    auto first=worker.snapshot();check(first.integrated_frames==1&&first.tracking==TrackingState::acquired,"first pose integrated");
    check(worker.submit(frame(2)),"submit missing markers");waitProcessed(worker,2);
    auto lost=worker.snapshot();check(lost.pose_rejected==1&&lost.integrated_frames==1&&
      lost.retained_voxels==first.retained_voxels&&lost.coverage.observed_cells==first.coverage.observed_cells&&
      lost.tracking==TrackingState::lost,"lost pose cannot update model");
    check(worker.submit(frame(3)),"submit reacquisition");worker.finish();
    check(worker.snapshot().tracking==TrackingState::reacquired&&worker.session().acceptedFrames()==2&&
      worker.events().size()==3&&worker.events()[0].tracking.view_id!=worker.events()[2].tracking.view_id,
      "reacquired distinct view");
    check(!worker.submit(frame(4)),"closed worker refuses submissions");

    // Exercise the same worker used by live and archival replay: recover
    // a unique depth outlier, then reject ambiguous evidence without
    // changing the model. The original frame remains independently archived.
    auto redundant=fixture;redundant.markers.push_back({13,100,100,10});
    redundant.markers.push_back({14,200,0,10});
    unsigned robust_calls=0;
    LiveScanWorker robust_worker(redundant,camera,[&](const auto&,const auto&,const auto&,const auto&){
      auto result=markers(0);
      result.push_back({13,{.1,-.1,1.03}});result.push_back({14,{.2,0,1}});
      if(++robust_calls==2)result[4].camera_m.z-=.04;
      return result;
    },1000);
    check(robust_worker.submit(frame(1)),"submit redundant markers");waitProcessed(robust_worker,1);
    const auto supported=robust_worker.snapshot();
    check(supported.integrated_frames==1&&supported.pose_rejected==0,"recovered frame integrated");
    check(robust_worker.submit(frame(2)),"submit two wrong depths");robust_worker.finish();
    const auto rejected_pose=robust_worker.snapshot();
    check(rejected_pose.integrated_frames==1&&rejected_pose.pose_rejected==1&&
      supported.retained_voxels==rejected_pose.retained_voxels&&
      robust_worker.events()[0].tracking.pose&&robust_worker.events()[0].tracking.pose->excluded_marker==13&&
      !robust_worker.events()[1].tracking.pose,"recovered evidence logged, invalid pose not reused");

    // Deterministically block the first detector call, then overwrite the
    // one pending candidate. Release the gate even if a submit fails.
    std::promise<void> entered,release;
    auto gate=release.get_future().share();auto ready=entered.get_future();
    unsigned queue_calls=0;
    LiveScanWorker bounded(fixture,camera,[&](const auto&,const auto&,const auto&,const auto&){
      if(++queue_calls==1){entered.set_value();gate.wait();}return markers(0);
    },100);
    bool queue_ok=false,duplicate_rejected=false;
    try{
      bounded.submit(frame(1));
      if(ready.wait_for(std::chrono::seconds(3))==std::future_status::ready){
        bounded.submit(frame(2));bounded.submit(frame(3));
        try{bounded.submit(frame(3));}catch(const std::invalid_argument&){duplicate_rejected=true;}
        const auto s=bounded.snapshot();queue_ok=s.submitted==3&&s.superseded==1&&s.processed==0;
      }
    }catch(...){release.set_value();throw;}
    release.set_value();bounded.finish();
    const auto b=bounded.snapshot();
    check(queue_ok&&duplicate_rejected&&b.processed==2&&b.submitted==b.processed+b.superseded+b.abandoned&&
      bounded.events().back().identity.index==3,"one-slot queue/drop accounting/drain");

    LiveScanWorker failing(fixture,camera,[](const auto&,const auto&,const auto&,const auto&)->std::vector<MarkerObservation>{
      throw std::runtime_error("injected detector failure");
    });
    failing.submit(frame(1));bool failed=false;
    try{failing.finish();}catch(const std::runtime_error&){failed=true;}
    check(failed&&failing.snapshot().failed&&failing.snapshot().abandoned==1&&
      failing.snapshot().integrated_frames==0,"worker failure propagates");
    std::cout<<"Live worker ownership, loss/recovery, queue limits and failure tests passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
