#include <libfreenect2/frame_listener_impl.h>
#include <iostream>
#include <memory>
#include <limits>
#include <new>
#include <cstdint>
#include <thread>
#include <stdexcept>

int main()
{
  using namespace libfreenect2;
  SyncMultiFrameListener listener(Frame::Depth);
  FrameMap frames;
  if (listener.waitForNewFrame(frames, 5)) return 1;
  auto first = std::make_unique<Frame>(2, 2, 4);
  if (first->timestamp != 0 || first->sequence != 0) return 2;
  if (!listener.onNewFrame(Frame::Depth, first.get())) return 3;
  first.release();
  if (!listener.waitForNewFrame(frames, 100)) return 4;
  auto second = std::make_unique<Frame>(2, 2, 4);
  if (listener.onNewFrame(Frame::Depth, second.get())) {
    second.release();
    listener.release(frames);
    return 5;
  }
  listener.release(frames);
  if (!listener.onNewFrame(Frame::Depth, second.get())) return 6;
  second.release();
  if (!listener.waitForNewFrame(frames, 100)) return 7;
  listener.release(frames);
  const size_t maximum = (std::numeric_limits<size_t>::max)();
  const auto rejects = [](size_t w, size_t h, size_t bpp) {
    try { Frame invalid(w, h, bpp); }
    catch (const std::bad_array_new_length &) { return true; }
    return false;
  };
  if (!rejects(maximum, 2, 1)) return 8;
  if (!rejects(maximum / 2, 1, 3)) return 9;
  if (!rejects(maximum, 1, 1)) return 10;
  Frame aligned(512, 424, 4);
  if (reinterpret_cast<std::uintptr_t>(aligned.data) % 64 != 0) return 11;
  unsigned char external[4] = {};
  { Frame borrowed(1, 1, 4, external); if (borrowed.data != external) return 12; }
  // Opt-in mode overlaps consumer work with one bounded pending set.
  SyncMultiFrameListener buffered(Frame::Color | Frame::Depth | Frame::Ir,
      SyncMultiFrameListener::Buffering::OnePendingSet);
  const auto send = [&](Frame::Type type, uint32_t seq, uint32_t stamp) {
    auto frame = std::make_unique<Frame>(2,2,4);
    frame->sequence = seq;
    frame->timestamp = stamp;
    const bool accepted = buffered.onNewFrame(type, frame.get());
    if (accepted) frame.release();
    return accepted;
  };
  if (!send(Frame::Color, 100, 1000) || !send(Frame::Ir, 1, 500) ||
      !send(Frame::Depth, 1, 500) || !buffered.waitForNewFrame(frames, 100)) return 13;
  // Simulate the decoder producing while the viewer retains frame 1.
  bool producer_ok = false;
  std::thread producer([&] {
    producer_ok = send(Frame::Color, 101, 1100) && send(Frame::Ir, 2, 600) &&
        send(Frame::Depth, 2, 600) && !send(Frame::Color, 102, 1200);
  });
  producer.join();
  if (!producer_ok || frames.at(Frame::Depth)->sequence != 1 || buffered.hasNewFrame() ||
      buffered.waitForNewFrame(frames, 5)) return 14;
  FrameMap pending;
  if (buffered.waitForNewFrame(pending, 5)) return 15;
  // Releasing an empty (failed wait) map must not unlock the outstanding set.
  buffered.release(pending);
  if (buffered.hasNewFrame()) return 16;
  buffered.release(frames);
  if (!buffered.hasNewFrame() || !buffered.waitForNewFrame(pending, 100) ||
      pending.at(Frame::Depth)->sequence != 2 || pending.at(Frame::Ir)->sequence != 2 ||
      pending.at(Frame::Color)->sequence != 101) return 17;
  buffered.release(pending);
  // IR from packet 4 must not be grouped with depth from packet 3.
  if (!send(Frame::Depth, 3, 700) || !send(Frame::Ir, 4, 800) ||
      !send(Frame::Color, 103, 1300) || buffered.hasNewFrame() ||
      !send(Frame::Depth, 4, 801) || buffered.hasNewFrame() ||
      !send(Frame::Ir, 4, 801) || !buffered.waitForNewFrame(frames, 100)) return 18;
  if (frames.at(Frame::Ir)->timestamp != frames.at(Frame::Depth)->timestamp ||
      frames.at(Frame::Depth)->sequence != 4) return 19;
  buffered.release(frames);
  if (buffered.onNewFrame(Frame::Depth, nullptr)) return 20;
  bool invalid_subscription = false;
  try { SyncMultiFrameListener invalid(0); }
  catch (const std::invalid_argument &) { invalid_subscription = true; }
  if (!invalid_subscription) return 21;
  // Pending data owned by the listener is released at destruction.
  struct CountedFrame : Frame {
    int &count;
    explicit CountedFrame(int &n) : Frame(2,2,4), count(n) {}
    ~CountedFrame() override { ++count; }
  };
  int destroyed = 0;
  {
    SyncMultiFrameListener lifecycle(Frame::Depth, SyncMultiFrameListener::Buffering::OnePendingSet);
    if (!lifecycle.onNewFrame(Frame::Depth, new CountedFrame(destroyed)) ||
        !lifecycle.waitForNewFrame(frames,100) ||
        !lifecycle.onNewFrame(Frame::Depth, new CountedFrame(destroyed))) return 22;
    lifecycle.release(frames);
    if (destroyed != 1) return 23;
  }
  if (destroyed != 2) return 24;
  std::cout << "Frame listener regression passed (legacy and bounded pending modes)\n";
  return 0;
}
