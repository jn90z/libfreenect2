#include <libfreenect2/frame_listener_impl.h>
#include <iostream>
#include <memory>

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
  std::cout << "Frame listener regression passed\n";
  return 0;
}
