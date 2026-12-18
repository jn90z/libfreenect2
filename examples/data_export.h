#pragma once
// Snapshot exporters operate on owned data, never on a live listener buffer.
#include "frame_view.h"
#include <libfreenect2/registration.h>
#include <limits>
#include <ostream>
#include <string>

namespace kinect_viewer
{
constexpr int depth_width = 512;
constexpr int depth_height = 424;
constexpr size_t depth_pixels = size_t(depth_width) * depth_height;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "PFM and PLY require IEEE-754 binary32");

inline bool copyDepth(const libfreenect2::Frame &frame, std::vector<float> &out)
{
  using libfreenect2::Frame;
  if (!frame.data || frame.status || frame.format != Frame::Float ||
      frame.width != depth_width || frame.height != depth_height || frame.bytes_per_pixel != 4)
    return false;
  out.resize(depth_pixels);
  std::memcpy(out.data(), frame.data, depth_pixels * sizeof(float));
  return true;
}

inline void writeFloatLE(std::ostream &out, const float &value)
{
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  const unsigned char bytes[4] = {
      static_cast<unsigned char>(bits), static_cast<unsigned char>(bits >> 8),
      static_cast<unsigned char>(bits >> 16), static_cast<unsigned char>(bits >> 24)};
  out.write(reinterpret_cast<const char*>(bytes), sizeof(bytes));
}

// Grayscale PFM: binary32 millimeters, little endian, bottom row first.
// Preserve invalid measurements exactly; no uint16 conversion or normalization.
inline bool writeDepthPfm(std::ostream &out, const std::vector<float> &depth)
{
  if (depth.size() != depth_pixels) return false;
  out << "Pf\n512 424\n-1.0\n";
  for (int row = depth_height - 1; row >= 0 && out; --row)
    for (int col = 0; col < depth_width && out; ++col)
      writeFloatLE(out, depth[size_t(row) * depth_width + col]);
  return out.good();
}

// Factory-calibrated colored XYZ, in meters. Retain valid geometry even when
// factory registration produced a black (unmapped or black scene) color.
inline bool writePointCloudPly(std::ostream &out,
                              const std::vector<float> &undistorted,
                              const Image &registered,
                              const libfreenect2::Freenect2Device::IrCameraParams &ir,
                              const libfreenect2::Freenect2Device::ColorCameraParams &color)
{
  using namespace libfreenect2;
  if (undistorted.size() != depth_pixels || registered.pixels.size() != depth_pixels ||
      registered.width != depth_width || registered.height != depth_height ||
      !std::isfinite(ir.fx) || !std::isfinite(ir.fy) || ir.fx <= 0 || ir.fy <= 0 ||
      !std::isfinite(ir.cx) || !std::isfinite(ir.cy))
    return false;

  // Use the driver's existing metric geometry implementation, not a second
  // independent camera model. The temporary frame owns its buffer.
  Registration registration(ir, color);
  Frame frame(depth_width, depth_height, 4, nullptr, Frame::Float);
  std::memcpy(frame.data, undistorted.data(), depth_pixels * sizeof(float));
  struct Point { float x, y, z; uint32_t rgb; };
  std::vector<Point> points;
  points.reserve(depth_pixels);
  for (int row = 0; row < depth_height; ++row)
    for (int col = 0; col < depth_width; ++col)
    {
      Point point{};
      registration.getPointXYZ(&frame, row, col, point.x, point.y, point.z);
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || point.z <= 0)
        continue;
      point.rgb = registered.pixels[size_t(row) * depth_width + col];
      points.push_back(point);
    }
  out << "ply\nformat binary_little_endian 1.0\n"
         "comment units meters; Kinect depth camera coordinates\n"
         "element vertex " << std::to_string(points.size()) <<
         "\nproperty float x\nproperty float y\nproperty float z\n"
         "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  for (const auto &point : points)
  {
    if (!out) return false;
    writeFloatLE(out, point.x);
    writeFloatLE(out, point.y);
    writeFloatLE(out, point.z);
    const unsigned char rgb[3] = {static_cast<unsigned char>(point.rgb >> 16),
        static_cast<unsigned char>(point.rgb >> 8), static_cast<unsigned char>(point.rgb)};
    out.write(reinterpret_cast<const char*>(rgb), sizeof(rgb));
  }
  return out.good();
}
}
