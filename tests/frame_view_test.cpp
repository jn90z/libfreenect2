#include "frame_view.h"
#include "snapshot_bmp.h"
#include "data_export.h"
#include "measurement.h"
#include "recording.h"
#include "playback.h"
#include "stream_health.h"
#include "capture_settings.h"
#include "viewer_preferences.h"
#include "preview_builder.h"
#include <thread>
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
  if (convertFrame(color, Frame::Color, image) || !image.pixels.empty() || image.width || image.height) return 3;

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
  if (copyDepth(raw, copied) || !copied.empty()) return 12;
  raw.status = 0;
  if (!copyDepth(raw, copied)) return 12;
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
  // Recording stores decoded pixels, not display-normalized IR or depth.
  namespace rec = recording;
  rec::FrameSet written;
  std::memset(written.color.data, 0x55, rec::color_bytes);
  written.color.format = Frame::RGBX;
  written.color.timestamp = 123;
  written.color.sequence = 42;
  std::memcpy(written.depth.data, samples.data(), rec::depth_bytes);
  std::memset(written.ir.data, 0, rec::depth_bytes);
  const float ir_sample = 65535.0f;
  std::memcpy(written.ir.data, &ir_sample, 4);
  written.ir.sequence = 41;
  color_params.mx_x0y3 = 0.123f;
  std::ostringstream capture(std::ios::binary);
  if (!rec::writeHeader(capture, intrinsics, color_params) ||
      !rec::writeSet(capture, 0, written.color, written.depth, written.ir) ||
      !rec::writeSet(capture, 33333, written.color, written.depth, written.ir) ||
      !rec::finish(capture)) return 34;
  const auto bytes = capture.str();
  constexpr size_t header_size = 8 + 35 * 4;
  constexpr size_t record_size = 9 + 36 + rec::payload_bytes;
  if (bytes.size() != header_size + 2 * record_size + 1) return 35;
  std::istringstream playback(bytes, std::ios::binary);
  decltype(intrinsics) replay_ir{};
  decltype(color_params) replay_color{};
  rec::FrameSet read;
  if (!rec::readHeader(playback, replay_ir, replay_color) ||
      replay_ir.fx != intrinsics.fx || replay_color.mx_x0y3 != color_params.mx_x0y3 ||
      rec::readSet(playback, read) != rec::ReadResult::frame || read.delta_us != 0 ||
      read.color.format != Frame::RGBX || read.color.timestamp != 123 || read.color.sequence != 42 ||
      read.ir.sequence != 41 ||
      std::memcmp(read.color.data, written.color.data, rec::color_bytes) ||
      std::memcmp(read.depth.data, written.depth.data, rec::depth_bytes) ||
      std::memcmp(read.ir.data, written.ir.data, rec::depth_bytes) ||
      rec::readSet(playback, read) != rec::ReadResult::frame || read.delta_us != 33333 ||
      rec::readSet(playback, read) != rec::ReadResult::end) return 36;
  std::istringstream truncated(bytes.substr(0, bytes.size()-2), std::ios::binary);
  if (!rec::readHeader(truncated, replay_ir, replay_color) ||
      rec::readSet(truncated, read) != rec::ReadResult::frame ||
      rec::readSet(truncated, read) != rec::ReadResult::invalid) return 37;
  std::istringstream missing_footer(bytes.substr(0, header_size + record_size), std::ios::binary);
  if (!rec::readHeader(missing_footer, replay_ir, replay_color) ||
      rec::readSet(missing_footer, read) != rec::ReadResult::frame ||
      rec::readSet(missing_footer, read) != rec::ReadResult::invalid) return 38;
  std::string damaged = bytes.substr(0, header_size + 13);
  damaged[header_size + 9] = 0; // invalid color format
  std::istringstream corrupt(damaged, std::ios::binary);
  if (!rec::readHeader(corrupt, replay_ir, replay_color) ||
      rec::readSet(corrupt, read) != rec::ReadResult::invalid) return 39;
  damaged[0] = 'X';
  std::istringstream bad_header(damaged, std::ios::binary);
  if (rec::readHeader(bad_header, replay_ir, replay_color)) return 40;
  std::ostringstream invalid_capture;
  replay_ir.fx = 0;
  written.depth.status = 1;
  if (rec::writeHeader(invalid_capture, replay_ir, replay_color) ||
      rec::writeSet(invalid_capture, 0, written.color, written.depth, written.ir) ||
      !invalid_capture.str().empty()) return 41;
  // Sequence gaps are per sensor stream, and wrap must not imply loss.
  SequenceHealth sequence;
  sequence.observe(0xfffffffeu);
  sequence.observe(0xffffffffu);
  sequence.observe(0);
  sequence.observe(3);
  sequence.observe(3);
  sequence.observe(2); // backwards/reset
  sequence.observe(3);
  sequence.observe(20000); // implausibly large jump
  sequence.observe(20001);
  if (sequence.observed != 9 || sequence.missing != 2 ||
      sequence.duplicates != 1 || sequence.discontinuities != 2) return 42;
  ReconnectBudget disabled(false);
  if (disabled.next(CaptureResult::timed_out, false) || disabled.attempts()) return 43;
  ReconnectBudget startup(true);
  if (startup.next(CaptureResult::retryable_error, false) ||
      startup.next(CaptureResult::fatal_error, false) ||
      startup.next(CaptureResult::done, false) ||
      startup.next(CaptureResult::timed_out, true) || startup.attempts()) return 44;
  ReconnectBudget recovery(true);
  if (!recovery.next(CaptureResult::timed_out, false) || recovery.attempts() != 1 ||
      recovery.next(CaptureResult::done, false) || recovery.next(CaptureResult::fatal_error, false) ||
      recovery.next(CaptureResult::retryable_error, true)) return 45;
  for (unsigned i = 2; i <= ReconnectBudget::maximum_attempts; ++i)
    if (!recovery.next(CaptureResult::retryable_error, false) || recovery.attempts() != i) return 46;
  if (recovery.next(CaptureResult::timed_out, false)) return 47;
  // Verify the configuration route without issuing any hardware commands.
  struct FakeConfig
  {
    float MinDepth = -1, MaxDepth = -1;
    bool EnableBilateralFilter = false, EnableEdgeAwareFilter = false;
  };
  struct FakeDevice
  {
    FakeConfig config;
    unsigned configured = 0, exposure_calls = 0;
    ExposureMode mode = ExposureMode::unchanged;
    float value = 0, gain = 0;
    void setConfiguration(FakeConfig c) { config = c; ++configured; }
    void setColorAutoExposure(float v) { mode = ExposureMode::automatic; value = v; ++exposure_calls; }
    void setColorSemiAutoExposure(float v) { mode = ExposureMode::semi_automatic; value = v; ++exposure_calls; }
    void setColorManualExposure(float v, float g) { mode = ExposureMode::manual; value = v; gain = g; ++exposure_calls; }
  };
  CaptureSettings settings;
  FakeDevice fake;
  if (!applyCaptureSettings(fake, FakeConfig{}, settings) ||
      fake.configured != 1 || fake.exposure_calls != 0 ||
      fake.config.MinDepth != 0.5f || fake.config.MaxDepth != 4.5f ||
      !fake.config.EnableBilateralFilter || !fake.config.EnableEdgeAwareFilter) return 48;
  settings.bilateral = false;
  settings.edge_aware = false;
  for (size_t d = 0; d < depth_presets.size(); ++d)
  {
    settings.depth = d;
    for (size_t e = 1; e < exposure_presets.size(); ++e)
    {
      settings.exposure = e;
      FakeDevice target;
      const auto &preset = exposure_presets[e];
      if (!applyCaptureSettings(target, FakeConfig{}, settings) ||
          target.configured != 1 || target.exposure_calls != 1 ||
          target.mode != preset.mode || target.value != preset.value ||
          (preset.mode == ExposureMode::manual && target.gain != preset.gain) ||
          target.config.MinDepth != depth_presets[d].minimum ||
          target.config.MaxDepth != depth_presets[d].maximum ||
          target.config.EnableBilateralFilter || target.config.EnableEdgeAwareFilter) return 49;
    }
  }
  settings.exposure = exposure_presets.size();
  FakeDevice invalid_device;
  if (applyCaptureSettings(invalid_device, FakeConfig{}, settings) ||
      invalid_device.configured || invalid_device.exposure_calls) return 50;
  settings.exposure = 0;
  settings.depth = depth_presets.size();
  if (applyCaptureSettings(invalid_device, FakeConfig{}, settings) ||
      invalid_device.configured || invalid_device.exposure_calls) return 51;
  // V2 round trip preserves every bit, including the unused color byte and
  // invalid float values. A separate v1 test above guarantees old playback.
  written.depth.status = 0;
  rec::Codec encoder;
  std::ostringstream compressed(std::ios::binary);
  uint64_t stored_bytes = 0;
  if (!rec::writeHeader(compressed, intrinsics, color_params, rec::Version::v2) ||
      !rec::writeCompressedSet(compressed, encoder, 0, written.color, written.depth, written.ir, stored_bytes) ||
      !rec::writeCompressedSet(compressed, encoder, 33333, written.color, written.depth, written.ir, stored_bytes) ||
      !rec::finish(compressed)) return 52;
  const std::string packed = compressed.str();
  if (packed.size() != header_size + stored_bytes + 1 || packed.size() >= bytes.size()/10) return 53;
  rec::Codec decoder;
  rec::Version version{};
  std::istringstream packed_input(packed, std::ios::binary);
  if (!rec::readHeader(packed_input, replay_ir, replay_color, version) || version != rec::Version::v2 ||
      rec::readSet(packed_input, read, version, &decoder) != rec::ReadResult::frame ||
      read.color.sequence != written.color.sequence || read.color.timestamp != written.color.timestamp ||
      read.color.format != written.color.format ||
      std::memcmp(read.color.data, written.color.data, rec::color_bytes) ||
      std::memcmp(read.depth.data, written.depth.data, rec::depth_bytes) ||
      std::memcmp(read.ir.data, written.ir.data, rec::depth_bytes) ||
      rec::readSet(packed_input, read, version, &decoder) != rec::ReadResult::frame ||
      read.delta_us != 33333 || rec::readSet(packed_input, read, version, &decoder) != rec::ReadResult::end) return 54;
  std::istringstream v1_input(bytes, std::ios::binary);
  if (!rec::readHeader(v1_input, replay_ir, replay_color, version) || version != rec::Version::v1 ||
      rec::readSet(v1_input, read, version, &decoder) != rec::ReadResult::frame) return 55;
  // First frame length begins after marker, delta, format, timestamp, sequence.
  constexpr size_t first_length = header_size + 9 + 12;
  uint32_t first_size = 0;
  std::memcpy(&first_size, packed.data()+first_length, 4);
  if (first_size < 8 || first_length+4+first_size >= packed.size()) return 56;
  std::string bad_packed = packed;
  bad_packed[first_length+4+first_size-1] ^= 1; // checksum corruption
  std::istringstream checksum_bad(bad_packed, std::ios::binary);
  if (!rec::readHeader(checksum_bad, replay_ir, replay_color, version) ||
      rec::readSet(checksum_bad, read, version, &decoder) != rec::ReadResult::invalid) return 57;
  bad_packed = packed;
  std::memset(bad_packed.data()+first_length, 0xff, 4); // oversized length
  std::istringstream oversized(bad_packed, std::ios::binary);
  if (!rec::readHeader(oversized, replay_ir, replay_color, version) ||
      rec::readSet(oversized, read, version, &decoder) != rec::ReadResult::invalid) return 58;
  std::istringstream packed_truncated(packed.substr(0, packed.size()-2), std::ios::binary);
  if (!rec::readHeader(packed_truncated, replay_ir, replay_color, version) ||
      rec::readSet(packed_truncated, read, version, &decoder) != rec::ReadResult::frame ||
      rec::readSet(packed_truncated, read, version, &decoder) != rec::ReadResult::invalid) return 59;
  // Incompressible data must also round-trip without large expansion.
  uint32_t random = 0x98765432u;
  for (size_t i = 0; i < rec::depth_bytes; ++i)
  {
    random ^= random << 13; random ^= random >> 17; random ^= random << 5;
    written.depth.data[i] = static_cast<unsigned char>(random);
  }
  std::ostringstream block(std::ios::binary);
  uint64_t block_bytes = 0;
  if (!encoder.writeBlock(block, written.depth.data, rec::depth_bytes, block_bytes) ||
      block_bytes > ZSTD_compressBound(rec::depth_bytes)+4) return 60;
  std::istringstream block_input(block.str(), std::ios::binary);
  if (!decoder.readBlock(block_input, read.depth.data, rec::depth_bytes) ||
      std::memcmp(read.depth.data, written.depth.data, rec::depth_bytes)) return 61;
  // A valid Zstandard frame without a checksum is not a valid K2REC v2
  // block. Generate one using the library rather than corrupting the flag.
  std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> unchecked_context(
      ZSTD_createCCtx(), &ZSTD_freeCCtx);
  std::vector<unsigned char> unchecked(ZSTD_compressBound(rec::depth_bytes));
  if (!unchecked_context ||
      ZSTD_isError(ZSTD_CCtx_setParameter(unchecked_context.get(), ZSTD_c_checksumFlag, 0))) return 98;
  const size_t unchecked_size = ZSTD_compress2(unchecked_context.get(), unchecked.data(),
      unchecked.size(), written.ir.data, rec::depth_bytes);
  if (ZSTD_isError(unchecked_size) || unchecked_size < 5 ||
      ZSTD_getFrameContentSize(unchecked.data(), unchecked_size) != rec::depth_bytes ||
      (unchecked[4] & 0x04u) != 0) return 99;
  const uint32_t unchecked_length = static_cast<uint32_t>(unchecked_size);
  std::ostringstream unchecked_block(std::ios::binary);
  if (!rec::put(unchecked_block, &unchecked_length, 4) ||
      !rec::put(unchecked_block, unchecked.data(), unchecked_size)) return 100;
  std::istringstream unchecked_input(unchecked_block.str(), std::ios::binary);
  if (decoder.readBlock(unchecked_input, read.ir.data, rec::depth_bytes)) return 101;
  // Two independently valid compressed frames in one block are forbidden.
  std::ostringstream small_block(std::ios::binary);
  uint64_t small_bytes = 0;
  if (!encoder.writeBlock(small_block, written.ir.data, rec::depth_bytes, small_bytes)) return 102;
  const auto small_payload = small_block.str().substr(4);
  const uint32_t joined_length = static_cast<uint32_t>(small_payload.size() * 2);
  if (joined_length > ZSTD_compressBound(rec::depth_bytes)) return 103;
  std::ostringstream joined(std::ios::binary);
  if (!rec::put(joined, &joined_length, 4) ||
      !rec::put(joined, small_payload.data(), small_payload.size()) ||
      !rec::put(joined, small_payload.data(), small_payload.size())) return 104;
  std::istringstream joined_input(joined.str(), std::ios::binary);
  if (decoder.readBlock(joined_input, read.ir.data, rec::depth_bytes)) return 105;
  // Rejected blocks must not poison the reused decoder context.
  std::istringstream recovered_block(small_block.str(), std::ios::binary);
  if (!decoder.readBlock(recovered_block, read.ir.data, rec::depth_bytes) ||
      std::memcmp(read.ir.data, written.ir.data, rec::depth_bytes)) return 106;
  std::ostringstream null_output(std::ios::binary);
  uint64_t null_bytes = 0;
  std::istringstream null_input(small_block.str(), std::ios::binary);
  if (encoder.writeBlock(null_output, nullptr, rec::depth_bytes, null_bytes) ||
      decoder.readBlock(null_input, nullptr, rec::depth_bytes) ||
      !null_output.str().empty() || null_bytes || null_input.tellg() != std::streampos(0)) return 107;

  // A truncated header (or unsupported version for legacy-only callers)
  // must leave the previous calibration and format unchanged.
  decltype(intrinsics) unchanged_ir = intrinsics;
  decltype(color_params) unchanged_color = color_params;
  unchanged_ir.fx = 1234.0f;
  unchanged_color.fx = 4321.0f;
  auto unchanged_version = rec::Version::v1;
  std::istringstream partial_header(packed.substr(0, 12), std::ios::binary);
  if (rec::readHeader(partial_header, unchanged_ir, unchanged_color, unchanged_version) ||
      unchanged_ir.fx != 1234.0f || unchanged_color.fx != 4321.0f ||
      unchanged_version != rec::Version::v1) return 108;
  std::istringstream unsupported_header(packed, std::ios::binary);
  if (rec::readHeader(unsupported_header, unchanged_ir, unchanged_color) ||
      unchanged_ir.fx != 1234.0f || unchanged_color.fx != 4321.0f) return 109;
  std::ostringstream unsupported_capture(std::ios::binary);
  if (rec::writeHeader(unsupported_capture, intrinsics, color_params, static_cast<rec::Version>(99)) ||
      !unsupported_capture.str().empty()) return 110;

  // Indexing reads headers and skips payloads, supporting both format versions.
  const auto never_cancel = []{ return false; };
  std::istringstream legacy_index_input(bytes, std::ios::binary);
  if (!rec::readHeader(legacy_index_input, replay_ir, replay_color, version) || version != rec::Version::v1) return 62;
  auto legacy_index = rec::buildIndex(legacy_index_input, version, never_cancel);
  if (legacy_index.status != rec::IndexStatus::complete || legacy_index.entries.size() != 2 ||
      legacy_index.entries[0].offset != static_cast<std::streamoff>(header_size) ||
      legacy_index.entries[1].offset != static_cast<std::streamoff>(header_size+record_size) ||
      rec::readIndexedSet(legacy_index_input, legacy_index.entries[1], read, version, decoder) != rec::ReadResult::frame ||
      read.delta_us != 33333 ||
      rec::readIndexedSet(legacy_index_input, legacy_index.entries[0], read, version, decoder) != rec::ReadResult::frame ||
      read.delta_us != 0) return 63;
  std::istringstream v2_index_input(packed, std::ios::binary);
  if (!rec::readHeader(v2_index_input, replay_ir, replay_color, version) || version != rec::Version::v2) return 64;
  auto v2_index = rec::buildIndex(v2_index_input, version, never_cancel);
  if (v2_index.status != rec::IndexStatus::complete || v2_index.entries.size() != 2 ||
      v2_index.entries[1].delta_us != 33333 ||
      rec::readIndexedSet(v2_index_input, v2_index.entries[1], read, version, decoder) != rec::ReadResult::frame ||
      read.delta_us != 33333 ||
      rec::readIndexedSet(v2_index_input, v2_index.entries[0], read, version, decoder) != rec::ReadResult::frame ||
      read.delta_us != 0) return 65;
  // A truncated tail leaves the earlier complete frame seekable.
  std::istringstream index_truncated(packed.substr(0, packed.size()-2), std::ios::binary);
  if (!rec::readHeader(index_truncated, replay_ir, replay_color, version)) return 66;
  auto recovered = rec::buildIndex(index_truncated, version, never_cancel);
  if (recovered.status != rec::IndexStatus::incomplete || recovered.entries.size() != 1 ||
      rec::readIndexedSet(index_truncated, recovered.entries[0], read, version, decoder) != rec::ReadResult::frame) return 67;
  std::istringstream index_bad(bad_packed, std::ios::binary);
  if (!rec::readHeader(index_bad, replay_ir, replay_color, version)) return 68;
  auto rejected = rec::buildIndex(index_bad, version, never_cancel);
  if (rejected.status != rec::IndexStatus::incomplete || !rejected.entries.empty()) return 69;
  std::istringstream index_limited(packed, std::ios::binary);
  if (!rec::readHeader(index_limited, replay_ir, replay_color, version)) return 70;
  auto limited = rec::buildIndex(index_limited, version, never_cancel, 1);
  if (limited.status != rec::IndexStatus::limit || limited.entries.size() != 1) return 71;
  std::istringstream index_cancelled(packed, std::ios::binary);
  if (!rec::readHeader(index_cancelled, replay_ir, replay_color, version) ||
      rec::buildIndex(index_cancelled, version, []{ return true; }).status != rec::IndexStatus::cancelled) return 72;
  // Transport rejects outdated decode results after a seek and never wraps
  // on stepping. Resume at the last frame explicitly restarts from frame 1.
  PlaybackCursor cursor;
  if (cursor.next()) return 73;
  cursor.begin(3, false);
  if (cursor.next() != 0u || !cursor.publish(0, cursor.generation) || cursor.next() != 1u) return 74;
  const auto stale_generation = cursor.generation;
  cursor.toggle();
  if (!cursor.paused || cursor.next() || cursor.publish(1, stale_generation)) return 75;
  cursor.step(true);
  const auto stepping_generation = cursor.generation;
  cursor.seek(2);
  if (cursor.publish(1, stepping_generation) || !cursor.publish(2, cursor.generation) ||
      !cursor.paused || cursor.next()) return 76;
  cursor.step(true);
  if (cursor.next() != 2u || !cursor.publish(2, cursor.generation)) return 77;
  cursor.toggle();
  if (cursor.paused || cursor.next() != 0u || !cursor.publish(0, cursor.generation)) return 78;
  cursor.step(false);
  if (cursor.next() != 0u || !cursor.publish(0, cursor.generation)) return 79;
  cursor.seek(9999);
  if (cursor.next() != 2u) return 80;
  // Local preferences have no path-dependent fields and round-trip exactly.
  ViewerPreferences pref;
  pref.backend = "cl";
  pref.serial = "TEST=123456";
  pref.reconnect = false;
  pref.capture.exposure = 12;
  pref.capture.depth = 3;
  pref.capture.bilateral = false;
  pref.capture.edge_aware = true;
  std::ostringstream preference_text;
  if (!writePreferences(preference_text, pref)) return 81;
  const std::string valid_pref = preference_text.str();
  ViewerPreferences parsed;
  std::istringstream preference_input(valid_pref);
  if (!readPreferences(preference_input, parsed) ||
      parsed.backend != pref.backend || parsed.serial != pref.serial ||
      parsed.reconnect != pref.reconnect || parsed.capture.exposure != pref.capture.exposure ||
      parsed.capture.depth != pref.capture.depth || parsed.capture.bilateral != pref.capture.bilateral ||
      parsed.capture.edge_aware != pref.capture.edge_aware) return 82;
  std::string windows_pref;
  for (char c : valid_pref) { if (c == '\n') windows_pref += '\r'; windows_pref += c; }
  std::istringstream windows_input(windows_pref);
  if (!readPreferences(windows_input, parsed)) return 83;
  // Invalid, duplicated, unknown, truncated or oversized fields must not
  // partially change the destination object.
  const auto reject = [&](std::string input) {
    ViewerPreferences unchanged = pref;
    std::istringstream malformed(input);
    if (readPreferences(malformed, unchanged)) return false;
    std::ostringstream check;
    return writePreferences(check, unchanged) && check.str() == valid_pref;
  };
  if (!reject(valid_pref + "backend=cpu\n") ||
      !reject(valid_pref + "unknown=1\n") ||
      !reject(valid_pref.substr(0, valid_pref.find("edge_aware"))) ||
      !reject(std::string(preference_file_limit+1, 'x'))) return 84;
  const auto replaced = [&](const char *from, const char *to) {
    auto result = valid_pref;
    result.replace(result.find(from), std::strlen(from), to);
    return result;
  };
  if (!reject(replaced("SETTINGS=1","SETTINGS=2")) ||
      !reject(replaced("exposure=12","exposure=99")) ||
      !reject(replaced("depth=3","depth=-1")) ||
      !reject(replaced("reconnect=0","reconnect=true")) ||
      !reject(replaced("backend=cl","backend=gl")) ||
      !reject(replaced("depth=3","depth=184467440737095516160"))) return 85;
  pref.serial = "invalid\nserial";
  std::ostringstream invalid_pref;
  if (writePreferences(invalid_pref, pref) || !invalid_pref.str().empty()) return 86;
  // Pool ownership survives a worker/UI handoff and a retained frozen frame.
  std::shared_ptr<std::vector<int>> held;
  {
    RecyclePool<std::vector<int>, 1> pool;
    auto first = pool.acquire();
    first->assign(100, 42);
    auto *first_storage = first.get();
    held = first;
    first.reset();
    auto second = pool.acquire();
    if (second.get() == first_storage || held->front() != 42) return 87;
    auto *second_storage = second.get();
    std::thread consumer([second = std::move(second)]() mutable { second.reset(); });
    consumer.join();
    auto reused = pool.acquire();
    if (reused.get() != second_storage) return 88;
  }
  if (!held || held->front() != 42) return 89;
  held.reset();

  // Exercise the actual preview pipeline with synthetic color/depth/IR sets.
  // Retaining a snapshot must prevent reuse of its memory, while releasing it
  // permits the next frame to overwrite the same large vector allocations.
  raw.status = 0;
  color.status = 0;
  color.format = Frame::BGRX;
  color.exposure = 8.0f;
  Frame ir_frame(512, 424, 4, nullptr, Frame::Float);
  std::memset(ir_frame.data, 0, depth_pixels*4);
  libfreenect2::FrameMap synthetic{{Frame::Color,&color},{Frame::Depth,&raw},{Frame::Ir,&ir_frame}};
  PreviewBuilder builder(intrinsics, color_params);
  auto frozen = builder.build(synthetic);
  if (frozen->raw_depth.size() != depth_pixels || frozen->raw_depth[0] != 1000.0f ||
      frozen->images[0].pixels.empty() || frozen->images[3].pixels.empty() ||
      frozen->exposure != 8.0f) return 90;
  const float next_depth = 2000.0f;
  std::memcpy(raw.data, &next_depth, sizeof(next_depth));
  auto latest = builder.build(synthetic);
  if (latest.get() == frozen.get() || latest->raw_depth[0] != 2000.0f || frozen->raw_depth[0] != 1000.0f) return 91;
  const auto *preview_slot = latest.get();
  const auto *color_storage = latest->images[0].pixels.data();
  const auto *depth_storage = latest->raw_depth.data();
  const auto *cloud_storage = latest->cloud.data();
  latest->recorded_sets = 99;
  latest.reset();
  latest = builder.build(synthetic);
  if (latest.get() != preview_slot || latest->images[0].pixels.data() != color_storage ||
      latest->raw_depth.data() != depth_storage || latest->cloud.data() != cloud_storage ||
      latest->recorded_sets) return 92;
  latest.reset();
  color.status = 1;
  synthetic.erase(Frame::Depth);
  latest = builder.build(synthetic);
  if (latest.get() != preview_slot || !latest->images[0].pixels.empty() ||
      !latest->images[1].pixels.empty() || !latest->images[3].pixels.empty() ||
      !latest->raw_depth.empty() || !latest->undistorted_depth.empty() || !latest->cloud.empty() ||
      latest->exposure != 0 || latest->invalid_frames != 2 || frozen->raw_depth[0] != 1000.0f) return 93;
  // Reusable z-buffer and image must produce identical projection results.
  OrbitCamera reusable_camera;
  if (!fitCloud(cloud, reusable_camera)) return 94;
  Image reused_render, reference_render;
  std::vector<double> zscratch;
  if (!renderCloudInto(cloud, reusable_camera, reused_render, zscratch, 64,64) ||
      !renderCloud(cloud, reusable_camera, reference_render, 64,64) ||
      reused_render.pixels != reference_render.pixels) return 95;
  const auto *zdata = zscratch.data();
  const auto *rdata = reused_render.pixels.data();
  if (!renderCloudInto(cloud, reusable_camera, reused_render, zscratch, 64,64) ||
      zscratch.data() != zdata || reused_render.pixels.data() != rdata) return 96;
  reusable_camera.reset();
  if (renderCloudInto(cloud, reusable_camera, reused_render, zscratch, 64,64) ||
      !reused_render.pixels.empty()) return 97;
  std::cout << "Portable viewer conversions, exports, projection, measurement, recording, settings, playback and buffer recycling passed\n";
  return 0;
}
