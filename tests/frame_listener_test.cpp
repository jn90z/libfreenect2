#include <libfreenect2/frame_listener_impl.h>
#include <iostream>
#include <memory>
#include <limits>
#include <new>
#include <cstdint>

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
  std::cout << "Frame listener regression passed\n";
  return 0;
}
