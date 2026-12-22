#pragma once
// Shared capture/playback preview construction and owned storage.
#include "data_export.h"
#include "stream_health.h"
#include "recycle_pool.h"
#include "preview_budget.h"
#include <chrono>
#include <libfreenect2/frame_listener_impl.h>
#include <array>
#include <utility>

namespace kinect_viewer
{
using libfreenect2::Frame;
using libfreenect2::FrameMap;
using libfreenect2::Registration;
using libfreenect2::Freenect2Device;
struct Preview
{
  std::array<Image, 4> images;
  std::vector<float> raw_depth;
  std::vector<float> undistorted_depth;
  std::vector<CloudPoint> cloud;
  std::string sensor_id="unknown"; // legacy recording headers have no serial
  Freenect2Device::IrCameraParams ir{};
  Freenect2Device::ColorCameraParams color{};
  unsigned fps = 0;
  int cloud_stride = 2;
  double build_ms = 0;
  uint64_t frame_sets = 0;
  uint64_t invalid_frames = 0;
  uint64_t recorded_sets = 0;
  uint64_t recorded_bytes = 0;
  std::array<SequenceHealth, 3> health{};
  uint64_t wait_polls = 0;
  float exposure = 0, gain = 0, gamma = 0;
};

// Live and offline streams use the same conversion and registration path.
class PreviewBuilder
{
public:
  PreviewBuilder(Freenect2Device::IrCameraParams ir, Freenect2Device::ColorCameraParams color, std::string sensor_id="unknown")
    : ir_(ir), color_(color), registration_(ir, color), sensor_id_(std::move(sensor_id)) {}
  std::shared_ptr<Preview> build(const FrameMap &frames)
  {
    const auto started=std::chrono::steady_clock::now();
    auto preview = pool_.acquire();
    preview->cloud_stride=budget_.stride();
    preview->build_ms=0;
    // Reset metadata independently of the large vectors. Successful conversions
    // overwrite same-sized buffers without clearing or zero-filling them first.
    preview->fps = 0;
    preview->frame_sets = preview->invalid_frames = preview->recorded_sets = preview->recorded_bytes = preview->wait_polls = 0;
    preview->health = {};
    preview->exposure = preview->gain = preview->gamma = 0;
    preview->sensor_id = sensor_id_;
    preview->ir = {};
    preview->color = {};
    constexpr std::array<Frame::Type, 3> types{Frame::Color, Frame::Depth, Frame::Ir};
    for (size_t i = 0; i < types.size(); ++i)
    {
      const auto found = frames.find(types[i]);
      if (found == frames.end() || !found->second)
      {
        clearImage(preview->images[i]);
        ++invalid_frames_;
      }
      else if (!convertFrame(*found->second, types[i], preview->images[i])) ++invalid_frames_;
    }
    if (!preview->images[0].pixels.empty())
    {
      const auto &color = *frames.at(Frame::Color);
      preview->exposure = color.exposure;
      preview->gain = color.gain;
      preview->gamma = color.gamma;
    }
    // Preserve the decoded depth samples before the listener releases them.
    if (!preview->images[1].pixels.empty())
      copyDepth(*frames.at(Frame::Depth), preview->raw_depth);
    else preview->raw_depth.clear();
    if (!preview->images[0].pixels.empty() && !preview->images[1].pixels.empty())
    {
      registration_.apply(frames.at(Frame::Color), frames.at(Frame::Depth), &undistorted_,
                         &registered_, true, &bigdepth_, color_map_.data());
      if (convertFrame(registered_, Frame::Color, preview->images[3], true))
      {
        copyDepth(undistorted_, preview->undistorted_depth);
        preview->ir = ir_;
        preview->color = color_;
        // Adapt interactive display density only. The full retained depth
        // and registered RGB remain available for measurement and export.
        sampleCloudInto(registration_, undistorted_, preview->images[3], preview->cloud, preview->cloud_stride);
      }
      else
      {
        preview->undistorted_depth.clear();
        preview->cloud.clear();
      }
    }
    else
    {
      clearImage(preview->images[3]);
      preview->undistorted_depth.clear();
      preview->cloud.clear();
    }
    preview->invalid_frames = invalid_frames_;
    preview->build_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
    // A slow conversion/registration may not be fixed by decimating the cloud.
    // This governor is best-effort and cannot promise a particular frame rate.
    budget_.observe(preview->build_ms);
    return preview;
  }
private:
  Freenect2Device::IrCameraParams ir_;
  Freenect2Device::ColorCameraParams color_;
  Registration registration_;
  std::string sensor_id_;
  Frame undistorted_{512,424,4,nullptr,Frame::Float};
  Frame registered_{512,424,4,nullptr,Frame::BGRX};
  Frame bigdepth_{1920,1082,4,nullptr,Frame::Float};
  std::vector<int> color_map_ = std::vector<int>(512 * 424);
  uint64_t invalid_frames_ = 0;
  RecyclePool<Preview> pool_;
  PreviewBudget budget_;
};

}
