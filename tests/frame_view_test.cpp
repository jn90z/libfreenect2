#include "frame_view.h"
#include "snapshot_bmp.h"
#include <sstream>
#include <limits>
#include <iostream>

int main()
{
  using libfreenect2::Frame;
  using namespace kinect_viewer;
  Image image;
  Frame color(1920, 1080, 4);
  std::memset(color.data, 0, color.width * color.height * 4);
  color.data[0] = 11; color.data[1] = 22; color.data[2] = 33;
  color.format = Frame::RGBX;
  if (!convertFrame(color, Frame::Color, image) || image.pixels[0] != 0x0b1621u) return 1;
  color.format = Frame::BGRX;
  if (!convertFrame(color, Frame::Color, image) || (image.pixels[0] & 0xffffffu) != 0x21160bu) return 2;
  color.status = 1;
  if (convertFrame(color, Frame::Color, image)) return 3;

  Frame depth(512, 424, 4);
  depth.format = Frame::Float;
  std::memset(depth.data, 0, depth.width * depth.height * 4);
  const float values[] = {500.0f, 4500.0f, 2500.0f, -1.0f,
      std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
  std::memcpy(depth.data, values, sizeof(values));
  if (!convertFrame(depth, Frame::Depth, image) ||
      image.pixels[0] != 0xffffffu || image.pixels[1] != 0 ||
      image.pixels[2] != 0x7f7f7fu || image.pixels[3] != 0 ||
      image.pixels[4] != 0 || image.pixels[5] != 0) return 4;
  const float ir[] = {0.0f, 1500.0f, 3000.0f};
  std::memcpy(depth.data, ir, sizeof(ir));
  if (!convertFrame(depth, Frame::Ir, image) || image.pixels[0] != 0 ||
      image.pixels[1] != 0x7f7f7fu || image.pixels[2] != 0xffffffu) return 5;
  Frame wrong(1, 1, 4);
  wrong.format = Frame::Float;
  if (convertFrame(wrong, Frame::Depth, image)) return 6;
  Frame registered(512, 424, 4, nullptr, Frame::RGBX);
  std::memset(registered.data, 0, registered.width * registered.height * 4);
  registered.data[0] = 11; registered.data[1] = 22; registered.data[2] = 33;
  if (convertFrame(registered, Frame::Color, image) ||
      !convertFrame(registered, Frame::Color, image, true) || image.pixels[0] != 0x0b1621u ||
      image.width != 512 || image.height != 424) return 10;
  Image sample;
  sample.width = 2;
  sample.height = 2;
  sample.pixels = {0x112233u, 0x445566u, 0x778899u, 0xaabbccu};
  std::ostringstream bitmap(std::ios::binary | std::ios::out);
  if (!writeBmp(bitmap, sample)) return 7;
  const auto encoded = bitmap.str();
  if (encoded.size() != 70 || encoded[0] != 'B' || encoded[1] != 'M' ||
      static_cast<unsigned char>(encoded[10]) != 54 ||
      static_cast<unsigned char>(encoded[22]) != 0xfe ||
      static_cast<unsigned char>(encoded[23]) != 0xff ||
      static_cast<unsigned char>(encoded[28]) != 32 ||
      static_cast<unsigned char>(encoded[54]) != 0x33 ||
      static_cast<unsigned char>(encoded[55]) != 0x22 ||
      static_cast<unsigned char>(encoded[56]) != 0x11 ||
      static_cast<unsigned char>(encoded[66]) != 0xcc) return 8;
  sample.pixels.pop_back();
  std::ostringstream invalid;
  if (writeBmp(invalid, sample) || !invalid.str().empty()) return 9;
  std::cout << "Portable viewer pixel conversions and snapshot encoding passed\n";
  return 0;
}
