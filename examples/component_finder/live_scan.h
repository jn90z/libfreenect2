#pragma once
// Bounded acquisition/analysis ownership boundary. Producer moves an owned
// rectified frame into one pending slot; only the consumer touches the model.
// A superseded candidate is counted and NEVER integrated. An optional archive
// callback preserves every admitted frame before analysis, on the worker.
#include "marker_observation.h"
#include <chrono>
#include <condition_variable>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

namespace component_finder::scan {
constexpr size_t live_width=512,live_height=424,live_pixels=live_width*live_height;
constexpr size_t max_live_submissions=6000; // 10 Hz x 600 seconds
struct FrameIdentity {
  uint64_t index=0,host_us=0; // monotonic session-local index/host elapsed
  uint32_t color_sequence=0,depth_sequence=0,color_ticks=0,depth_ticks=0;
};
struct RegisteredFrame {
  FrameIdentity identity;
  std::vector<float> depth_mm;
  std::vector<uint32_t> rgb; // packed 0x00RRGGBB; high byte ignored
};
inline bool validLiveCamera(const CameraProfile &p){
  return valid(p)&&p.width==live_width&&p.height==live_height&&p.pixel_center==.5;
}
inline bool validFrame(const RegisteredFrame &f){
  return f.identity.index>0&&f.depth_mm.size()==live_pixels&&f.rgb.size()==live_pixels;
}
inline std::vector<uint8_t> grayImage(const RegisteredFrame &f){
  if(!validFrame(f))throw std::invalid_argument("Invalid registered frame");
  std::vector<uint8_t> gray(live_pixels);
  for(size_t i=0;i<gray.size();++i){
    const auto p=f.rgb[i];
    gray[i]=uint8_t((29u*(p&255)+150u*((p>>8)&255)+77u*((p>>16)&255)+128u)>>8);
  }
  return gray;
}
// Use the same float operations and half-pixel convention as the driver's
// Registration::getPointXYZ and viewer PLY exporter. This avoids building
// the full cloud on the capture thread (or when tracking is unavailable).
inline std::vector<Sample> sampleRectifiedKinect(const CameraProfile &p,const RegisteredFrame &f){
  if(!validLiveCamera(p)||!validFrame(f))throw std::invalid_argument("Invalid Kinect rectified frame");
  const float fx=1/float(p.fx),fy=1/float(p.fy),cx=float(p.cx),cy=float(p.cy);
  std::vector<Sample> points;points.reserve(live_pixels);
  for(size_t y=0;y<live_height;++y)for(size_t x=0;x<live_width;++x){
    const auto i=y*live_width+x;
    const float z=f.depth_mm[i]/1000.0f;
    if(!std::isfinite(z)||z<=.001f)continue;
    const float mx=float((x+.5-cx)*fx*z),my=float((y+.5-cy)*fy*z);
    if(!std::isfinite(mx)||!std::isfinite(my))continue;
    const auto rgb=f.rgb[i];
    points.push_back({{mx,my,z},{uint8_t(rgb>>16),uint8_t(rgb>>8),uint8_t(rgb)}});
  }
  return points;
}
struct LiveEvent {
  FrameIdentity identity;
  TrackingResult tracking;
  size_t markers=0,roi_points=0;
  double analysis_ms=0;
};
struct LiveStatus {
  size_t submitted=0,superseded=0,abandoned=0,processed=0,pose_rejected=0;
  size_t integrated_frames=0,retained_voxels=0;
  uint64_t last_index=0;
  TrackingState tracking=TrackingState::unavailable;
  Coverage coverage;
  bool failed=false,cloud_limited=false,limit_reached=false;
};
class LiveScanWorker {
public:
  using Detect=std::function<std::vector<MarkerObservation>(const FixtureProfile&,const CameraProfile&,
    const std::vector<uint8_t>&,const std::vector<float>&)>;
  using Archive=std::function<void(const RegisteredFrame&)>;
private:
  FixtureProfile fixture_;
  CameraProfile camera_;
  Detect detect_;
  Archive archive_;
  size_t processed_limit_;
  Session session_;
  PoseTracker tracker_;
  std::vector<LiveEvent> events_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  std::unique_ptr<const RegisteredFrame> pending_;
  LiveStatus status_;
  bool closed_=false;
  uint64_t last_submitted_=0,last_host_us_=0;
  std::exception_ptr error_;
  std::thread worker_;

  void loop() noexcept {
    try{
      while(true){
        std::unique_ptr<const RegisteredFrame> frame;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          ready_.wait(lock,[&]{return closed_||pending_;});
          if(!pending_)return;
          frame=std::move(pending_);ready_.notify_all();
        }
        const auto start=std::chrono::steady_clock::now();
        if(archive_)archive_(*frame); // failure prevents integration and successful finalization
        auto gray=grayImage(*frame);
        const auto obs=detect_(fixture_,camera_,gray,frame->depth_mm);
        if(obs.size()>64)throw std::runtime_error("Detector exceeded observation limit");
        auto tracking=tracker_.update(obs);
        size_t accepted=0;
        if(tracking.pose){
          const auto points=sampleRectifiedKinect(camera_,*frame);
          accepted=session_.addFrame(points,tracking.pose->anchors,tracking.view_id);
        }
        const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        events_.push_back({frame->identity,tracking,obs.size(),accepted,ms});
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++status_.processed;
          if(!tracking.pose)++status_.pose_rejected;
          status_.last_index=frame->identity.index;
          status_.tracking=tracking.state;
          status_.integrated_frames=size_t(session_.acceptedFrames());
          status_.retained_voxels=session_.cloud().size();
          status_.cloud_limited=session_.cloudLimited();
          status_.coverage=session_.coverage();
          if(status_.processed>=processed_limit_){
            status_.limit_reached=true;closed_=true;
            if(pending_){pending_.reset();++status_.abandoned;}
            ready_.notify_all();return;
          }
        }
      }
    }catch(...){
      std::lock_guard<std::mutex> lock(mutex_);
      error_=std::current_exception();status_.failed=true;closed_=true;
      ++status_.abandoned; // failed in-flight frame is not completed
      if(pending_){pending_.reset();++status_.abandoned;}
      ready_.notify_all();
    }
  }
  void close(bool discard) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_=true;
      if(discard&&pending_){pending_.reset();++status_.abandoned;}
    }
    ready_.notify_all();
    if(worker_.joinable())worker_.join();
  }
public:
  LiveScanWorker(FixtureProfile fixture,CameraProfile camera,Detect detect,size_t voxel_budget=max_voxels,
                 Archive archive={},size_t processed_limit=max_live_submissions)
    :fixture_(std::move(fixture)),camera_(std::move(camera)),detect_(std::move(detect)),
     archive_(std::move(archive)),processed_limit_(processed_limit),session_(fixture_.fixture,voxel_budget),tracker_(fixture_) {
    if(!validLiveCamera(camera_)||!detect_||!processed_limit_||processed_limit_>max_live_submissions)throw std::invalid_argument("Invalid live camera or detector");
    events_.reserve(max_live_submissions);status_.coverage=session_.coverage();
    worker_=std::thread([this]{loop();});
  }
  ~LiveScanWorker(){close(true);}
  LiveScanWorker(const LiveScanWorker &)=delete;
  LiveScanWorker &operator=(const LiveScanWorker &)=delete;
  // Live capture may supersede a pending preview candidate. Offline replay
  // uses blocking submission, preserving order and every stored frame.
  bool submit(RegisteredFrame frame){return submitImpl(std::move(frame),false);}
  bool submitWait(RegisteredFrame frame){return submitImpl(std::move(frame),true);}
private:
  bool submitImpl(RegisteredFrame frame,bool preserve){
    if(!validFrame(frame))throw std::invalid_argument("Invalid registered frame");
    std::unique_lock<std::mutex> lock(mutex_);
    if(preserve)ready_.wait(lock,[&]{return closed_||!pending_;});
    if(closed_)return false;
    if(frame.identity.index<=last_submitted_||frame.identity.host_us<last_host_us_)
      throw std::invalid_argument("Nonmonotonic frame identity");
    if(status_.submitted>=max_live_submissions)throw std::runtime_error("Live submission limit reached");
    auto owned=std::make_unique<const RegisteredFrame>(std::move(frame));
    last_submitted_=owned->identity.index;last_host_us_=owned->identity.host_us;
    if(pending_)++status_.superseded;
    pending_=std::move(owned);++status_.submitted;ready_.notify_one();return true;
  }
public:
  LiveStatus snapshot()const{std::lock_guard<std::mutex> lock(mutex_);return status_;}
  // Explicit graceful stop drains the single pending candidate. Worker
  // exceptions are propagated, not mistaken for successful scan completion.
  void finish(){close(false);if(error_)std::rethrow_exception(error_);}
  // Result references are safe only after finish (or cancellation/join).
  const Session &session()const{
    if(worker_.joinable())throw std::logic_error("Finish worker before accessing model");
    return session_;
  }
  const std::vector<LiveEvent>& events()const{
    if(worker_.joinable())throw std::logic_error("Finish worker before accessing events");
    return events_;
  }
};
} // namespace component_finder::scan
