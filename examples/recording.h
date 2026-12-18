#pragma once
// K2REC v1: raw frame sets. K2REC v2: independent checksummed Zstandard frames.
// Both use little-endian IEEE-754 binary32, with fixed decoded dimensions.
// Never serialize C++ structs or allocate from file-controlled dimensions.
#include "frame_view.h"
#include <libfreenect2/libfreenect2.hpp>
#include <array>
#include <istream>
#include <ostream>
#include <limits>
#include <memory>
#include <zstd.h>

namespace kinect_viewer
{
namespace recording
{
using Device = libfreenect2::Freenect2Device;
using libfreenect2::Frame;
constexpr char magic[] = "K2REC001";
constexpr char compressed_magic[] = "K2REC002";
enum class Version { v1, v2 };
inline bool validVersion(Version version) { return version == Version::v1 || version == Version::v2; }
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
inline bool writeHeader(std::ostream &out, const Device::IrCameraParams &ir, const Device::ColorCameraParams &color,
                        Version version = Version::v1)
{
  return littleEndian() && validVersion(version) && validCalibration(ir, color) && put(out, version == Version::v2 ? compressed_magic : magic, 8) &&
      writeFields(out, ir, ir_fields) && writeFields(out, color, color_fields);
}
inline bool readHeader(std::istream &in, Device::IrCameraParams &ir, Device::ColorCameraParams &color, Version &version)
{
  char tag[8]{};
  if (!littleEndian() || !get(in, tag, sizeof(tag))) return false;
  Version parsed_version;
  if (std::memcmp(tag, magic, sizeof(tag)) == 0) parsed_version = Version::v1;
  else if (std::memcmp(tag, compressed_magic, sizeof(tag)) == 0) parsed_version = Version::v2;
  else return false;
  // Never publish partial calibration from a damaged or truncated header.
  Device::IrCameraParams parsed_ir{};
  Device::ColorCameraParams parsed_color{};
  if (!readFields(in, parsed_ir, ir_fields) || !readFields(in, parsed_color, color_fields) ||
      !validCalibration(parsed_ir, parsed_color)) return false;
  ir = parsed_ir;
  color = parsed_color;
  version = parsed_version;
  return true;
}
// Legacy helper refuses a v2 header rather than accidentally parsing raw data.
inline bool readHeader(std::istream &in, Device::IrCameraParams &ir, Device::ColorCameraParams &color)
{
  Version version{};
  Device::IrCameraParams parsed_ir{};
  Device::ColorCameraParams parsed_color{};
  if (!readHeader(in, parsed_ir, parsed_color, version) || version != Version::v1) return false;
  ir = parsed_ir;
  color = parsed_color;
  return true;
}

class Codec
{
public:
  bool writeBlock(std::ostream &out, const unsigned char *data, size_t bytes, uint64_t &written)
  {
    if (!littleEndian() || !data || !validSize(bytes)) return false;
    if (!encoder_)
    {
      encoder_.reset(ZSTD_createCCtx());
      if (!encoder_ || ZSTD_isError(ZSTD_CCtx_setParameter(encoder_.get(), ZSTD_c_compressionLevel, 1)) ||
          ZSTD_isError(ZSTD_CCtx_setParameter(encoder_.get(), ZSTD_c_checksumFlag, 1)))
      {
        encoder_.reset();
        return false;
      }
    }
    const size_t capacity = ZSTD_compressBound(bytes);
    if (!capacity || capacity > (std::numeric_limits<uint32_t>::max)()) return false;
    buffer_.resize(capacity);
    const size_t size = ZSTD_compress2(encoder_.get(), buffer_.data(), buffer_.size(), data, bytes);
    if (ZSTD_isError(size) || !size || size > capacity) return false;
    const uint32_t stored = static_cast<uint32_t>(size);
    if (!put(out, &stored, sizeof(stored)) || !put(out, buffer_.data(), size)) return false;
    written += sizeof(stored) + size;
    return true;
  }

  bool readBlock(std::istream &in, unsigned char *data, size_t bytes)
  {
    uint32_t stored = 0;
    // Never allocate from an unchecked length or trust a file's decoded size.
    if (!littleEndian() || !data || !validSize(bytes) || !get(in, &stored, sizeof(stored)) || stored < 5 ||
        stored > ZSTD_compressBound(bytes)) return false;
    buffer_.resize(stored);
    // K2REC v2 requires a checksummed ordinary Zstandard frame, even
    // though Zstandard itself permits unchecked frames. RFC 8878 section
    // 3.1.1.1.1: byte after the four-byte magic, bit 2 is checksum flag.
    // https://www.rfc-editor.org/rfc/rfc8878.html#section-3.1.1.1.1
    if (!get(in, buffer_.data(), stored) ||
        buffer_[0] != 0x28 || buffer_[1] != 0xb5 ||
        buffer_[2] != 0x2f || buffer_[3] != 0xfd || !(buffer_[4] & 0x04u) ||
        ZSTD_getFrameContentSize(buffer_.data(), stored) != bytes ||
        ZSTD_findFrameCompressedSize(buffer_.data(), stored) != stored) return false;
    if (!decoder_) decoder_.reset(ZSTD_createDCtx());
    if (!decoder_) return false;
    const size_t decoded = ZSTD_decompressDCtx(decoder_.get(), data, bytes, buffer_.data(), stored);
    return !ZSTD_isError(decoded) && decoded == bytes;
  }
private:
  static bool validSize(size_t bytes) { return bytes == color_bytes || bytes == depth_bytes; }
  std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> encoder_{nullptr, &ZSTD_freeCCtx};
  std::unique_ptr<ZSTD_DCtx, decltype(&ZSTD_freeDCtx)> decoder_{nullptr, &ZSTD_freeDCtx};
  std::vector<unsigned char> buffer_;
};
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
// V2 adds a bounded uint32 compressed length before each independent stream.
// Zstandard itself stores incompressible blocks raw, avoiding major expansion.
inline bool writeCompressedSet(std::ostream &out, Codec &codec, uint64_t delta_us,
                               const Frame &color, const Frame &depth, const Frame &ir,
                               uint64_t &stored_bytes)
{
  if (!littleEndian() || !matches(color, true) || !matches(depth, false) || !matches(ir, false)) return false;
  const uint8_t marker = 1;
  if (!put(out, &marker, 1) || !put(out, &delta_us, 8)) return false;
  uint64_t written = 9;
  for (const Frame *f : {&color, &depth, &ir})
  {
    const uint32_t format = static_cast<uint32_t>(f->format);
    if (!put(out, &format, 4) || !put(out, &f->timestamp, 4) || !put(out, &f->sequence, 4) ||
        !codec.writeBlock(out, f->data, f == &color ? color_bytes : depth_bytes, written)) return false;
    written += 12;
  }
  stored_bytes += written;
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
inline ReadResult readSet(std::istream &in, FrameSet &set, Version version = Version::v1, Codec *codec = nullptr)
{
  uint8_t marker = 0;
  if (!littleEndian() || !validVersion(version) || !get(in, &marker, 1)) return ReadResult::invalid;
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
    const size_t bytes = f == &set.color ? color_bytes : depth_bytes;
    if (version == Version::v2)
    {
      if (!codec || !codec->readBlock(in, f->data, bytes)) return ReadResult::invalid;
    }
    else if (!get(in, f->data, bytes)) return ReadResult::invalid;
  }
  return ReadResult::frame;
}
}
}
