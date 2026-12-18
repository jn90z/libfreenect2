#pragma once
#include "frame_view.h"
#include <limits>
#include <ostream>

namespace kinect_viewer
{
// Encode the display preview as an uncompressed, top-down 32-bit BMP.
// Depth and IR snapshots are intentionally display intensity, not raw sensor data.
inline bool writeBmp(std::ostream &out, const Image &image)
{
  if (image.width <= 0 || image.height <= 0) return false;
  constexpr uint32_t header_size = 54;
  const auto count = uint64_t(image.width) * uint64_t(image.height);
  if (count > ((std::numeric_limits<uint32_t>::max)() - header_size) / 4 ||
      count != image.pixels.size())
    return false;
  const uint32_t bytes = static_cast<uint32_t>(count * 4);
  unsigned char header[header_size]{};
  const auto put16 = [&header](size_t at, uint16_t value) {
    for (unsigned i = 0; i < 2; ++i) header[at + i] = static_cast<unsigned char>(value >> (8 * i));
  };
  const auto put32 = [&header](size_t at, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) header[at + i] = static_cast<unsigned char>(value >> (8 * i));
  };
  header[0] = 'B'; header[1] = 'M';
  put32(2, header_size + bytes);
  put32(10, header_size);
  put32(14, 40); // BITMAPINFOHEADER
  put32(18, static_cast<uint32_t>(image.width));
  put32(22, static_cast<uint32_t>(-image.height)); // top-down
  put16(26, 1);
  put16(28, 32);
  put32(34, bytes);
  out.write(reinterpret_cast<const char*>(header), sizeof(header));
  std::vector<unsigned char> row(static_cast<size_t>(image.width) * 4);
  for (int y = 0; y < image.height && out; ++y)
  {
    for (int x = 0; x < image.width; ++x)
    {
      const uint32_t pixel = image.pixels[static_cast<size_t>(y) * image.width + x];
      const size_t offset = static_cast<size_t>(x) * 4;
      row[offset] = static_cast<unsigned char>(pixel);
      row[offset + 1] = static_cast<unsigned char>(pixel >> 8);
      row[offset + 2] = static_cast<unsigned char>(pixel >> 16);
      row[offset + 3] = 0;
    }
    out.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size()));
  }
  return out.good();
}
}
