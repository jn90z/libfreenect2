#pragma once
#include "point_cloud.h"
#include <optional>
#include <stdexcept>

namespace kinect_viewer
{
// Shared drawing and hit-test geometry (image pixels, not window pixels).
struct ImageRect { int left=0, top=0, width=0, height=0; };
struct PixelPosition { int col=0, row=0; };

inline ImageRect fitImage(ImageRect area, int width, int height)
{
  if (area.width <= 0 || area.height <= 0 || width <= 0 || height <= 0) return {};
  int w = area.width, h = area.height;
  if (int64_t(w) * height <= int64_t(h) * width)
    h = (std::max)(1, int(int64_t(w) * height / width));
  else
    w = (std::max)(1, int(int64_t(h) * width / height));
  return {area.left + (area.width-w)/2, area.top + (area.height-h)/2, w, h};
}

inline std::optional<PixelPosition> screenToPixel(ImageRect rect, int x, int y,
                                                  int width, int height)
{
  const int64_t dx = int64_t(x)-rect.left, dy = int64_t(y)-rect.top;
  if (rect.width <= 0 || rect.height <= 0 || width <= 0 || height <= 0 ||
      dx < 0 || dy < 0 || dx >= rect.width || dy >= rect.height)
    return std::nullopt;
  return PixelPosition{int(dx*width/rect.width), int(dy*height/rect.height)};
}

inline std::optional<PixelPosition> pixelToScreen(ImageRect rect, PixelPosition pixel,
                                                  int width, int height)
{
  if (rect.width <= 0 || rect.height <= 0 || width <= 0 || height <= 0 ||
      pixel.col < 0 || pixel.row < 0 || pixel.col >= width || pixel.row >= height)
    return std::nullopt;
  return PixelPosition{rect.left + int((int64_t(pixel.col)*rect.width + rect.width/2)/width),
                       rect.top + int((int64_t(pixel.row)*rect.height + rect.height/2)/height)};
}

struct MeasurementPoint
{
  PixelPosition pixel;
  double x=0, y=0, z=0; // depth-camera coordinates in meters
  double rangeMm() const { return std::hypot(x,y,z)*1000; }
};

inline double distanceMm(const MeasurementPoint &a, const MeasurementPoint &b)
{
  return std::hypot(a.x-b.x, a.y-b.y, a.z-b.z)*1000;
}

// Own a frozen frame and its factory calibration; no pointers into the
// streaming listener and no possibility of measuring across two frame sets.
class MeasurementSession
{
public:
  using Device = libfreenect2::Freenect2Device;
  using Frame = libfreenect2::Frame;

  MeasurementSession(const std::vector<float> &undistorted,
                     const Device::IrCameraParams &ir, const Device::ColorCameraParams &color)
    : registration_(checkedParams(ir), color), depth_(depth_width, depth_height, 4, nullptr, Frame::Float)
  {
    if (undistorted.size() != depth_pixels) throw std::invalid_argument("Invalid depth snapshot");
    std::memcpy(depth_.data, undistorted.data(), depth_pixels * sizeof(float));
  }

  MeasurementSession(const MeasurementSession&) = delete;
  MeasurementSession& operator=(const MeasurementSession&) = delete;

  std::optional<MeasurementPoint> pointAt(PixelPosition pixel) const
  {
    float x,y,z;
    registration_.getPointXYZ(&depth_, pixel.row, pixel.col, x,y,z);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z < 0.5f || z > 4.5f)
      return std::nullopt;
    return MeasurementPoint{pixel,x,y,z};
  }

  bool select(PixelPosition pixel)
  {
    const auto point = pointAt(pixel);
    if (!point) return false;
    if (!first_ || second_) { first_ = point; second_.reset(); }
    else second_ = point;
    return true;
  }
  void clear() { first_.reset(); second_.reset(); }
  const std::optional<MeasurementPoint> &first() const { return first_; }
  const std::optional<MeasurementPoint> &second() const { return second_; }

private:
  static Device::IrCameraParams checkedParams(const Device::IrCameraParams &ir)
  {
    if (!std::isfinite(ir.fx) || !std::isfinite(ir.fy) || ir.fx <= 0 || ir.fy <= 0 ||
        !std::isfinite(ir.cx) || !std::isfinite(ir.cy))
      throw std::invalid_argument("Invalid depth calibration");
    return ir;
  }
  libfreenect2::Registration registration_;
  Frame depth_;
  std::optional<MeasurementPoint> first_, second_;
};
}
