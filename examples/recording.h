#pragma once
// K2REC v1: fixed-size decoded frame sets, little-endian IEEE-754 binary32.
// Never serialize C++ structs or allocate from file-controlled dimensions.
#include "frame_view.h"
#include <libfreenect2/libfreenect2.hpp>
#include <array>
#include <istream>
#include <ostream>
#include <limits>

namespace kinect_viewer
{
namespace recording
{
using Device = libfreenect2::Freenect2Device;
using libfreenect2::Frame;
constexpr char magic[] = "K2REC001";
constexpr size_t color_bytes = 1920 * 1080 * 4;
constexpr size_t depth_bytes = 512 * 424 * 4;
constexpr size_t payload_bytes = color_bytes + 2 * depth_bytes;
constexpr std::array<float Device::IrCameraParams::*, 9> ir_fields{
    &Device::IrCameraParams::fx,
    &Device::IrCameraParams::fy,
    &Device::IrCameraParams::cx,
    &Device::IrCameraParams::cy,
    &Device::IrCameraParams::k1,
    &Device::IrCameraParams::k2,
    &Device::IrCameraParams::k3,
    &Device::IrCameraParams::p1,
    &Device::IrCameraParams::p2};
constexpr std::array<float Device::ColorCameraParams::*, 26> color_fields{
    &Device::ColorCameraParams::fx,
    &Device::ColorCameraParams::fy,
    &Device::ColorCameraParams::cx,
    &Device::ColorCameraParams::cy,
    &Device::ColorCameraParams::shift_d,
    &Device::ColorCameraParams::shift_m,
    &Device::ColorCameraParams::mx_x3y0,
    &Device::ColorCameraParams::mx_x0y3,
    &Device::ColorCameraParams::mx_x2y1,
    &Device::ColorCameraParams::mx_x1y2,
    &Device::ColorCameraParams::mx_x2y0,
    &Device::ColorCameraParams::mx_x0y2,
    &Device::ColorCameraParams::mx_x1y1,
    &Device::ColorCameraParams::mx_x1y0,
    &Device::ColorCameraParams::mx_x0y1,
    &Device::ColorCameraParams::mx_x0y0,
    &Device::ColorCameraParams::my_x3y0,
    &Device::ColorCameraParams::my_x0y3,
    &Device::ColorCameraParams::my_x2y1,
    &Device::ColorCameraParams::my_x1y2,
    &Device::ColorCameraParams::my_x2y0,
    &Device::ColorCameraParams::my_x0y2,
    &Device::ColorCameraParams::my_x1y1,
    &Device::ColorCameraParams::my_x1y0,
    &Device::ColorCameraParams::my_x0y1,
    &Device::ColorCameraParams::my_x0y0};
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "Requires binary32");
inline bool littleEndian()
{
  const uint32_t n = 1;
  return *reinterpret_cast<const unsigned char*>(&n) == 1;
}
inline bool put(std::ostream &out, const void *data, size_t size)
{
  return bool(out.write(static_cast<const char*>(data), static_cast<std::streamsize>(size)));
}
inline bool get(std::istream &in, void *data, size_t size)
{
  return bool(in.read(static_cast<char*>(data), static_cast<std::streamsize>(size)));
}
template<class Params, size_t N>
bool validFields(const Params &p, const std::array<float Params::*, N> &fields)
{
  for (auto field : fields)
    if (!std::isfinite(p.*field)) return false;
  return p.fx > 0 && p.fy > 0;
}
inline bool validCalibration(const Device::IrCameraParams &ir, const Device::ColorCameraParams &color)
{
  return validFields(ir, ir_fields) && validFields(color, color_fields) && color.shift_d != 0;
}
template<class Params, size_t N>
bool writeFields(std::ostream &out, const Params &p, const std::array<float Params::*, N> &fields)
{
  for (auto field : fields) if (!put(out, &(p.*field), 4)) return false;
  return true;
}
template<class Params, size_t N>
bool readFields(std::istream &in, Params &p, const std::array<float Params::*, N> &fields)
{
  for (auto field : fields) if (!get(in, &(p.*field), 4)) return false;
  return true;
}
inline bool writeHeader(std::ostream &out, const Device::IrCameraParams &ir, const Device::ColorCameraParams &color)
{
  return littleEndian() && validCalibration(ir, color) && put(out, magic, 8) &&
      writeFields(out, ir, ir_fields) && writeFields(out, color, color_fields);
}
inline bool readHeader(std::istream &in, Device::IrCameraParams &ir, Device::ColorCameraParams &color)
{
  char tag[8]{};
  return littleEndian() && get(in, tag, sizeof(tag)) && std::memcmp(tag, magic, sizeof(tag)) == 0 &&
      readFields(in, ir, ir_fields) && readFields(in, color, color_fields) && validCalibration(ir, color);
}
inline bool matches(const Frame &f, bool color)
{
  return f.data && f.status == 0 && f.bytes_per_pixel == 4 &&
      f.width == (color ? 1920u : 512u) && f.height == (color ? 1080u : 424u) &&
      (color ? f.format == Frame::BGRX || f.format == Frame::RGBX : f.format == Frame::Float);
}
// Each record has a marker, elapsed host microseconds since the preceding set,
// and original format, timestamp and sequence for each of the three streams.
inline bool writeSet(std::ostream &out, uint64_t delta_us, const Frame &color, const Frame &depth, const Frame &ir)
{
  if (!littleEndian() || !matches(color, true) || !matches(depth, false) || !matches(ir, false)) return false;
  const uint8_t marker = 1;
  if (!put(out, &marker, 1) || !put(out, &delta_us, 8)) return false;
  for (const Frame *f : {&color, &depth, &ir})
  {
    const uint32_t format = static_cast<uint32_t>(f->format);
    if (!put(out, &format, 4) || !put(out, &f->timestamp, 4) || !put(out, &f->sequence, 4) ||
        !put(out, f->data, f == &color ? color_bytes : depth_bytes)) return false;
  }
  return true;
}
inline bool finish(std::ostream &out)
{
  const uint8_t marker = 0;
  return put(out, &marker, 1) && bool(out.flush());
}
struct FrameSet
{
  Frame color{1920, 1080, 4, nullptr, Frame::BGRX};
  Frame depth{512, 424, 4, nullptr, Frame::Float};
  Frame ir{512, 424, 4, nullptr, Frame::Float};
  uint64_t delta_us = 0;
  FrameSet() = default;
  FrameSet(const FrameSet &) = delete;
  FrameSet &operator=(const FrameSet &) = delete;
};
enum class ReadResult { frame, end, invalid };
inline ReadResult readSet(std::istream &in, FrameSet &set)
{
  uint8_t marker = 0;
  if (!littleEndian() || !get(in, &marker, 1)) return ReadResult::invalid;
  if (marker == 0) return in.peek() == std::char_traits<char>::eof() && in.eof() && !in.bad() ?
      ReadResult::end : ReadResult::invalid;
  if (marker != 1 || !get(in, &set.delta_us, 8)) return ReadResult::invalid;
  for (Frame *f : {&set.color, &set.depth, &set.ir})
  {
    uint32_t format = 0;
    if (!get(in, &format, 4) || !get(in, &f->timestamp, 4) || !get(in, &f->sequence, 4) ||
        (f == &set.color ? format != Frame::BGRX && format != Frame::RGBX : format != Frame::Float))
      return ReadResult::invalid;
    f->format = static_cast<Frame::Format>(format);
    if (!get(in, f->data, f == &set.color ? color_bytes : depth_bytes)) return ReadResult::invalid;
  }
  return ReadResult::frame;
}
}
}
