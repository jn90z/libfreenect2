#include <libfreenect2/registration.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <vector>

using namespace libfreenect2;

int main()
{
  Freenect2Device::IrCameraParams ir{};
  ir.fx = ir.fy = 365.0f;
  Freenect2Device::ColorCameraParams color{};
  color.fx = color.fy = color.shift_d = 1.0f;
  Registration registration(ir, color);

  Frame rgb(1920, 1080, 4), depth(512, 424, 4);
  Frame undistorted(512, 424, 4), registered(512, 424, 4);
  constexpr size_t depth_count = 512 * 424;
  constexpr size_t big_count = 1920 * 1082;
  auto *depth_data = reinterpret_cast<float*>(depth.data);
  auto *registered_data = reinterpret_cast<uint32_t*>(registered.data);
  auto *rgb_data = reinterpret_cast<uint32_t*>(rgb.data);
  std::fill_n(rgb_data, 1920 * 1080, uint32_t{0x00123456});
  std::fill_n(depth_data, depth_count, 1000.0f);
  depth_data[0] = std::numeric_limits<float>::quiet_NaN();
  depth_data[1] = std::numeric_limits<float>::infinity();
  depth_data[2] = -1.0f;
  std::vector<int> map(depth_count, -99);
  // Guard both ends; the old filter could write before the top-left padding.
  std::vector<float> storage(big_count + 2, -321.0f);
  Frame big(1920, 1082, 4, reinterpret_cast<unsigned char*>(storage.data() + 1));
  registration.apply(&rgb, &depth, &undistorted, &registered, true, &big, map.data());
  if (storage.front() != -321.0f || storage.back() != -321.0f) return 1;
  if (map[0] != -1 || map[1] != -1 || map[2] != -1 ||
      registered_data[0] != 0 || registered_data[1] != 0 || registered_data[2] != 0)
    return 2;
  if (map[3] != 0 || registered_data[3] != 0x00123456) return 3;
  // A left-edge filter must not spill into the far right of the previous row.
  if (!std::isinf(storage[1 + 1919])) return 4;

  float x, y, z, packed;
  registration.getPointXYZ(&undistorted, 0, 3, x, y, z);
  if (!std::isfinite(x) || !std::isfinite(y) || z != 1.0f) return 5;
  registration.getPointXYZ(&undistorted, 0, 1, x, y, z);
  if (!std::isnan(z)) return 6;
  registration.getPointXYZRGB(&undistorted, &registered, 424, 0, x, y, z, packed);
  if (!std::isnan(x) || !std::isnan(y) || !std::isnan(z) || packed != 0) return 7;
  registration.apply(-1, 0, 1000.0f, x, y);
  if (!std::isnan(x) || !std::isnan(y)) return 8;
  registration.apply(0, 0, 0.0f, x, y);
  if (!std::isnan(x) || !std::isnan(y)) return 9;

  Frame small(1, 1, 4);
  *reinterpret_cast<float*>(small.data) = -123.0f;
  registration.apply(&rgb, &depth, &undistorted, &registered, true, &small, map.data());
  if (*reinterpret_cast<float*>(small.data) != -123.0f) return 10;

  color.cx = -2.0f;
  color.cy = 1.0f;
  Registration outside(ir, color);
  outside.apply(&rgb, &depth, &undistorted, &registered, false, nullptr, map.data());
  if (std::any_of(map.begin(), map.end(), [](int n) { return n != -1; })) return 11;

  color.cx = 1919.0f;
  color.cy = 1079.0f;
  Registration right_edge(ir, color);
  right_edge.apply(&rgb, &depth, &undistorted, &registered, true, &big, map.data());
  if (storage.front() != -321.0f || storage.back() != -321.0f) return 12;
  if (map[3] != 1920 * 1080 - 1 || !std::isinf(storage[1 + 1920 * 1081])) return 13;

  color.cx = std::numeric_limits<float>::infinity();
  Registration invalid(ir, color);
  invalid.apply(&rgb, &depth, &undistorted, &registered, false, nullptr, map.data());
  if (std::any_of(map.begin(), map.end(), [](int n) { return n != -1; })) return 14;
  // Explicit typed frames and color byte order, without breaking legacy callers.
  Frame typed(512, 424, 4, depth.data, Frame::Float);
  if (typed.format != Frame::Float || typed.data != depth.data) return 15;
  rgb.format = Frame::RGBX;
  color.cx = color.cy = 0.0f;
  Registration typed_registration(ir, color);
  typed_registration.apply(&rgb, &typed, &undistorted, &registered, true, &big, map.data());
  if (registered.format != Frame::RGBX || undistorted.format != Frame::Float || big.format != Frame::Float) return 16;
  typed_registration.getPointXYZRGB(&undistorted, &registered, 0, 3, x, y, z, packed);
  const auto *pixel = reinterpret_cast<const unsigned char*>(&packed);
  if (z != 1.0f || pixel[0] != 0x12 || pixel[1] != 0x34 || pixel[2] != 0x56) return 17;
  typed.format = Frame::BGRX;
  registered_data[3] = 0xdeadbeefu;
  typed_registration.apply(&rgb, &typed, &undistorted, &registered);
  if (registered_data[3] != 0xdeadbeefu) return 18;
  typed_registration.getPointXYZ(&typed, 0, 3, x, y, z);
  if (!std::isnan(z)) return 19;
  std::cout << "Registration bounds and invalid depth regression passed\n";
  return 0;
}
