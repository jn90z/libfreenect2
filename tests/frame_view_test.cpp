#include "frame_view.h"
#include "snapshot_bmp.h"
#include "data_export.h"
#include "measurement.h"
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
  // Depth exports preserve binary32 samples, including invalid values.
  Frame raw(depth_width, depth_height, 4, nullptr, Frame::Float);
  std::memset(raw.data, 0, depth_pixels * 4);
  std::vector<float> samples(depth_pixels, 0.0f);
  samples[0] = 1000.0f;
  samples[1] = std::numeric_limits<float>::quiet_NaN();
  samples[2] = -12.5f;
  samples[3] = std::numeric_limits<float>::infinity();
  samples[depth_pixels - depth_width] = 42.5f;
  std::memcpy(raw.data, samples.data(), depth_pixels * 4);
  std::vector<float> copied;
  if (!copyDepth(raw, copied) || std::memcmp(copied.data(), samples.data(), depth_pixels * 4)) return 11;
  raw.status = 1;
  if (copyDepth(raw, copied)) return 12;
  const auto readLE = [](const std::string &bytes, size_t offset) {
    uint32_t bits = 0;
    for (unsigned i = 0; i < 4; ++i)
      bits |= uint32_t(static_cast<unsigned char>(bytes[offset+i])) << (8*i);
    float f;
    std::memcpy(&f, &bits, sizeof(f));
    return f;
  };
  std::ostringstream pfm(std::ios::binary | std::ios::out);
  if (!writeDepthPfm(pfm, copied)) return 13;
  auto data = pfm.str();
  const std::string pfm_header = "Pf\n512 424\n-1.0\n";
  const size_t top_row = pfm_header.size() + size_t(depth_height - 1) * depth_width * 4;
  if (data.compare(0, pfm_header.size(), pfm_header) != 0 ||
      data.size() != pfm_header.size() + depth_pixels * 4 ||
      readLE(data, pfm_header.size()) != 42.5f ||
      readLE(data, top_row) != 1000.0f ||
      !std::isnan(readLE(data, top_row + 4)) ||
      readLE(data, top_row + 8) != -12.5f ||
      !std::isinf(readLE(data, top_row + 12))) return 14;
  std::ostringstream malformed;
  if (writeDepthPfm(malformed, {1.0f}) || !malformed.str().empty()) return 15;

  // Only two valid depth samples in camera coordinates; color comes from the
  // registered image's normalized RGB value.
  libfreenect2::Freenect2Device::IrCameraParams intrinsics{};
  intrinsics.fx = intrinsics.fy = 100.0f;
  intrinsics.cx = intrinsics.cy = 0.5f;
  libfreenect2::Freenect2Device::ColorCameraParams color_params{};
  color_params.fx = color_params.fy = color_params.shift_d = 1.0f;
  Image rgb;
  rgb.width = depth_width; rgb.height = depth_height;
  rgb.pixels.resize(depth_pixels, 0x112233u);
  std::ostringstream ply(std::ios::binary | std::ios::out);
  if (!writePointCloudPly(ply, copied, rgb, intrinsics, color_params)) return 16;
  data = ply.str();
  const auto payload = data.find("end_header\n");
  if (payload == std::string::npos || data.find("element vertex 2\n") == std::string::npos) return 17;
  const size_t first = payload + std::strlen("end_header\n");
  if (data.size() != first + 2 * 15 || readLE(data, first) != 0.0f ||
      readLE(data, first + 4) != 0.0f || readLE(data, first + 8) != 1.0f ||
      static_cast<unsigned char>(data[first+12]) != 0x11 ||
      static_cast<unsigned char>(data[first+13]) != 0x22 ||
      static_cast<unsigned char>(data[first+14]) != 0x33 ||
      std::fabs(readLE(data, first+15+8) - 0.0425f) > 1e-6f) return 18;
  intrinsics.fx = 0;
  if (writePointCloudPly(malformed, copied, rgb, intrinsics, color_params) ||
      !malformed.str().empty()) return 19;
  // Shared geometry decimation must skip invalid samples and keep RGB.
  // Render synthetic points directly to verify depth ordering and safe clipping.
  OrbitCamera camera;
  const std::vector<CloudPoint> cloud{{0,0,1,0xff0000}, {0,0,2,0x0000ff},
      {std::numeric_limits<float>::infinity(),0,1,0xffffff}};
  if (!fitCloud(cloud, camera)) return 20;
  Image view;
  if (!renderCloud(cloud, camera, view, 64, 64) || view.pixels[32*64+32] != 0xff0000) return 21;
  camera.rotate(100, 100);
  camera.zoomBy(1000);
  if (!renderCloud(cloud, camera, view, 64, 64) || camera.zoom != 4.0) return 22;
  camera.reset();
  if (camera.fitted || renderCloud(cloud, camera, view, 64, 64) || fitCloud({}, camera)) return 23;
  if (!fitCloud(cloud, camera) || renderCloud(cloud, camera, view, 1025, 64)) return 24;
  intrinsics.fx = intrinsics.fy = 100.0f;
  intrinsics.cx = intrinsics.cy = 0.5f;
  libfreenect2::Registration sampling(intrinsics, color_params);
  raw.status = 0;
  const auto sampled = sampleCloud(sampling, raw, rgb, 2);
  if (sampled.size() != 1 || sampled[0].z != 1.0f || sampled[0].rgb != 0x112233u ||
      !sampleCloud(sampling, raw, rgb, 0).empty()) return 25;
  // Letterboxing must use the identical rectangle for rendering and clicking.
  const auto fitted = fitImage({0,0,800,600}, 512,424);
  if (fitted.width != 724 || fitted.height != 600 || fitted.left != 38 ||
      screenToPixel(fitted, 37, 0, 512,424) || screenToPixel(fitted,762,0,512,424)) return 26;
  const auto pixel = screenToPixel(fitted, 761,599,512,424);
  if (!pixel || pixel->col != 511 || pixel->row != 423) return 27;
  const auto center = pixelToScreen(fitted, {256,212},512,424);
  if (!center || !screenToPixel(fitted,center->col,center->row,512,424)) return 28;

  std::vector<float> measure(depth_pixels, 0.0f);
  measure[0] = 1000.0f;
  measure[100] = 1000.0f; // one meter to the right using fx=100
  measure[101] = 2000.0f;
  measure[102] = std::numeric_limits<float>::quiet_NaN();
  measure[103] = 4600.0f;
  measure[104] = 300.0f;
  MeasurementSession session(measure, intrinsics, color_params);
  measure[0] = 4000.0f; // original data can change after freezing
  if (!session.select({0,0}) || !session.first() ||
      std::abs(session.first()->rangeMm()-1000.0) > 0.01 ||
      session.select({102,0}) || session.select({103,0}) || session.select({104,0}) || session.select({512,0}) || session.second()) return 29;
  if (!session.select({100,0}) || !session.second() ||
      std::abs(distanceMm(*session.first(),*session.second())-1000.0) > 0.01) return 30;
  if (!session.select({101,0}) || session.second() || session.first()->z != 2.0) return 31;
  session.clear();
  if (session.first() || session.second()) return 32;
  if (!session.select({0,0}) || !session.select({101,0}) ||
      std::abs(distanceMm(*session.first(),*session.second()) - std::hypot(2.02,1.0)*1000) > 0.01) return 33;
  std::cout << "Portable viewer conversions, exports, projection and frozen measurements passed\n";
  return 0;
}
