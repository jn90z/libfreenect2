#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/protocol/response.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

int main(int argc, char **argv)
{
  using namespace libfreenect2;
  const std::string backend = argc > 1 ? argv[1] : "cpu";
  if (argc > 2 && std::string(argv[2]) == "--expect-unavailable")
  {
    // A missing display must not exit the process or start parser threads.
    for (int i = 0; i < 2; ++i)
    {
      std::unique_ptr<PacketPipeline> unavailable(createPacketPipeline(backend));
      if (!unavailable || unavailable->good() ||
          unavailable->getRgbPacketParser() || unavailable->getIrPacketParser())
      {
        std::cerr << "Expected a safely unavailable backend: " << backend << '\n';
        return 7;
      }
    }
    std::unique_ptr<PacketPipeline> cpu(createPacketPipeline("cpu"));
    if (!cpu || !cpu->good()) return 8;
    std::cout << "Unavailable backend safely rejected; CPU remains usable\n";
    return 0;
  }
  if (argc > 2 && std::string(argv[2]) == "--lifecycle")
  {
    for (int i = 0; i < 3; ++i)
    {
      std::unique_ptr<PacketPipeline> pipeline(createPacketPipeline(backend));
      if (!pipeline || !pipeline->good()) return 9;
    }
    std::cout << "Repeated backend construction and destruction passed\n";
    return 0;
  }
  SyncMultiFrameListener listener(Frame::Ir | Frame::Depth);
  std::unique_ptr<PacketPipeline> pipeline(createPacketPipeline(backend));
  if (!pipeline || !pipeline->good())
  {
    std::cerr << "Unavailable pipeline: " << backend << '\n';
    return 1;
  }
  auto *processor = pipeline->getDepthPacketProcessor();
  if (!processor) return 1;
  processor->setFrameListener(&listener);
  constexpr size_t pixels = 512*424;
  std::vector<float> x(pixels, 0), z(pixels, 4000);
  std::vector<short> lut(2048);
  for (size_t i = 0; i < lut.size(); ++i) lut[i] = static_cast<short>(i);
  std::vector<unsigned char> p0(sizeof(protocol::P0TablesResponse), 0);
  processor->loadXZTables(x.data(), z.data());
  processor->loadLookupTable(lut.data());
  processor->loadP0TablesFromCommandResponse(p0.data(), p0.size());

  // Synthetic uniform 11-bit phase samples with compatible frequencies.
  // The original packet layout stores nine planes of 512x424 samples.
  constexpr size_t plane_bytes = pixels*11/8;
  // The transport owns ten planes; nine hold the phase samples used below.
  std::vector<unsigned char> payload(10*plane_bytes, 0);
  constexpr double pi = 3.14159265358979323846;
  const std::array<double,3> frequencies{3,15,2};
  for (size_t frequency = 0; frequency < 3; ++frequency)
  {
    for (size_t phase = 0; phase < 3; ++phase)
    {
      const unsigned sample = static_cast<unsigned>(std::lround(1000 + 500*std::cos(2*pi*phase/3 + 2*pi/frequencies[frequency])));
      auto *plane = payload.data()+(frequency*3+phase)*plane_bytes;
      for (size_t i = 0; i < pixels; ++i)
      {
        const size_t bit = i*11, byte = bit/8;
        const unsigned packed = sample << (bit%8);
        plane[byte] |= static_cast<unsigned char>(packed);
        if (byte+1 < plane_bytes) plane[byte+1] |= static_cast<unsigned char>(packed >> 8);
        if (byte+2 < plane_bytes) plane[byte+2] |= static_cast<unsigned char>(packed >> 16);
      }
    }
  }
  DepthPacket packet{};
  packet.buffer = payload.data();
  packet.buffer_length = payload.size();
  auto readCenter = [&](bool bilateral, bool edge, float min_depth, float max_depth) {
    Freenect2Device::Config config;
    config.EnableBilateralFilter = bilateral;
    config.EnableEdgeAwareFilter = edge;
    config.MinDepth = min_depth;
    config.MaxDepth = max_depth;
    processor->setConfiguration(config);
    ++packet.sequence;
    ++packet.timestamp;
    processor->process(packet);
    FrameMap frames;
    if (!listener.waitForNewFrame(frames, 100)) return -1.0f;
    float value = -1;
    const auto *depth = frames.at(Frame::Depth);
    if (depth->status == 0 && depth->width == 512 && depth->height == 424 && depth->bytes_per_pixel == sizeof(float))
      std::memcpy(&value, depth->data + (size_t(212)*512+256)*sizeof(float), sizeof(float));
    listener.release(frames);
    std::cout << backend << ": bilateral=" << bilateral << " edge=" << edge
              << " range=" << min_depth << ".." << max_depth << " center=" << value << " mm\n";
    return value;
  };
  // The same interior sample should survive whether edge filtering is enabled
  // or disabled when the bilateral filter is off. Repeat after a bilateral pass
  // to catch stale-mask reuse.
  const float raw = readCenter(false, false, 0.5f, 4.5f);
  const float edge_only = readCenter(false, true, 0.5f, 4.5f);
  if (!(raw >= 500 && raw <= 4500) || !std::isfinite(edge_only) || std::abs(raw-edge_only) > 0.1f) return 2;
  const float both = readCenter(true, true, 0.5f, 4.5f);
  if (!std::isfinite(both) || both < 0) return 3;
  const float edge_again = readCenter(false,true,0.5f,4.5f);
  if (!std::isfinite(edge_again) || std::abs(edge_again-raw) > 0.1f) return 4;
  // Bounds are enforced independent of edge filtering.
  if (readCenter(false,false,5.0f,6.0f) != 0 || readCenter(false,true,5.0f,6.0f) != 0) return 5;
  if (readCenter(false,false,0.1f,0.4f) != 0 || readCenter(false,true,0.1f,0.4f) != 0) return 6;
  processor->setFrameListener(nullptr);
  std::cout << backend << " depth filter combinations and range clipping passed (synthetic depth " << raw << " mm)\n";
  return 0;
}
