#pragma once
// Display-only conversions. Sensor buffers remain owned by the frame listener.
#include <libfreenect2/frame_listener.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace kinect_viewer
{
struct Image
{
  int width = 0;
  int height = 0;
  std::vector<uint32_t> pixels; // Windows 32-bit BI_RGB: B,G,R,X byte order.
};

// Failed conversion must never leave an older image visible in recycled storage.
inline void clearImage(Image &image)
{
  image.width = image.height = 0;
  image.pixels.clear();
}

inline bool convertFrame(const libfreenect2::Frame &frame, libfreenect2::Frame::Type type,
                         Image &out, bool registered = false)
{
  using libfreenect2::Frame;
  const bool color = type == Frame::Color;
  if (!color && type != Frame::Ir && type != Frame::Depth)
    { clearImage(out); return false; }
  if (registered && !color) { clearImage(out); return false; }
  const int width = color && !registered ? 1920 : 512;
  const int height = color && !registered ? 1080 : 424;
  if (!frame.data || frame.status != 0 ||
      frame.width != static_cast<size_t>(width) || frame.height != static_cast<size_t>(height) ||
      frame.bytes_per_pixel != 4 ||
      (color ? frame.format != Frame::BGRX && frame.format != Frame::RGBX
             : frame.format != Frame::Float))
    { clearImage(out); return false; }
  out.width = width;
  out.height = height;
  out.pixels.resize(static_cast<size_t>(width) * height);
  if (color && frame.format == Frame::BGRX)
  {
    std::memcpy(out.pixels.data(), frame.data, out.pixels.size() * sizeof(uint32_t));
    return true;
  }
  for (size_t i = 0; i < out.pixels.size(); ++i)
  {
    const unsigned char *p = frame.data + i * 4;
    if (color)
      out.pixels[i] = (uint32_t(p[0]) << 16) | (uint32_t(p[1]) << 8) | p[2];
    else
    {
      float value;
      std::memcpy(&value, p, sizeof(value));
      float brightness = 0.0f;
      if (std::isfinite(value) && value > 0.0f)
      {
        if (type == Frame::Depth)
          brightness = 1.0f - std::clamp((value - 500.0f) / 4000.0f, 0.0f, 1.0f);
        else
          brightness = std::clamp(value / 3000.0f, 0.0f, 1.0f);
      }
      const auto gray = static_cast<uint32_t>(brightness * 255.0f);
      out.pixels[i] = gray * 0x010101u;
    }
  }
  return true;
}
}
