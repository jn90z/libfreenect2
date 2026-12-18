#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/frame_listener.hpp>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

using namespace libfreenect2;
constexpr size_t bytes = 10u * 512u * 424u * 11u / 8u;

class Listener : public FrameListener
{
public:
  std::vector<std::unique_ptr<Frame>> received;
  std::atomic<unsigned> count{0};
  bool onNewFrame(Frame::Type, Frame *frame) override
  {
    received.emplace_back(frame);
    ++count;
    return true;
  }
};

int main()
{
  struct Files {
    std::vector<std::string> paths;
    ~Files() { for (const auto &p : paths) std::remove(p.c_str()); std::filesystem::remove("k2_replay.test"); }
  } files;
  std::filesystem::create_directory("k2_replay.test");
  for (unsigned i = 1; i <= 3; ++i)
  {
    const auto path = i == 3 ? "k2_replay.test/3_depth_3.depth" :
        "k2_replay.test/k2_capture_prefix_" + std::to_string(i) + "_" + std::to_string(i) + ".depth";
    files.paths.push_back(path);
    std::ofstream out(path, std::ios::binary);
    std::vector<char> data(bytes, static_cast<char>(i));
    out.write(data.data(), data.size());
    if (!out) return 1;
  }
  // Existing files with malformed numeric fields must be skipped, not
  // silently accepted by atoi or narrowed into wrapped sensor counters.
  for (const auto *bad : {"k2_replay.test/capture_12x_4.depth", "k2_replay.test/capture_4_4294967296.depth"})
  {
    files.paths.emplace_back(bad);
    std::ofstream out(bad, std::ios::binary);
    const std::vector<char> data(bytes, 9);
    out.write(data.data(), data.size());
  }
  Listener listener;
  Freenect2Replay context;
  auto *device = context.openDevice(files.paths, new DumpPacketPipeline);
  if (!device || !device->stop()) return 2;
  device->setIrAndDepthFrameListener(&listener);
  for (unsigned pass = 0; pass < 2; ++pass)
  {
    if (!device->start()) return 3;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (listener.count < (pass + 1) * 6 && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    if (listener.count != (pass + 1) * 6) return 4;
    if (!device->stop() || !device->stop()) return 5;
  }
  // Retained raw IR and depth frames must remain intact even after pool reuse
  // and after the device frees its input buffer.
  if (!device->close() || !device->close() || device->start()) return 6;
  for (size_t i = 0; i < listener.received.size(); ++i)
  {
    const auto &frame = listener.received[i];
    const unsigned expected = (i / 2) % 3 + 1;
    if (frame->format != Frame::Raw || frame->bytes_per_pixel != bytes ||
        frame->sequence != expected || frame->timestamp != expected || frame->data[0] != expected ||
        frame->data[bytes-1] != expected) return 7;
  }
  std::cout << "Raw replay lifecycle and frame ownership passed\n";
  return 0;
}
