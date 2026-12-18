#include <libfreenect2/async_packet_processor.h>
#include <iostream>
#include <stdexcept>
#include <libfreenect2/logger.h>

struct TestPacket
{
  libfreenect2::Buffer *memory = nullptr;
  unsigned value = 0;
};

class Recorder : public libfreenect2::PacketProcessor<TestPacket>
{
public:
  unsigned count = 0;
  unsigned sum = 0;
  bool valid = true;

  void process(const TestPacket &packet) override
  {
    ++count;
    sum += packet.value;
    if (!packet.memory || packet.memory->length != 1 ||
        packet.memory->data[0] != packet.value)
      valid = false;
  }
};

class ThrowingRecorder : public Recorder
{
public:
  unsigned released = 0;
  bool unknown_exception = false;
  void process(const TestPacket &) override
  {
    ++count;
    if (unknown_exception) throw 123;
    throw std::runtime_error("injected decoder fault");
  }
  void releaseBuffer(TestPacket &packet) override
  {
    ++released;
    Recorder::releaseBuffer(packet);
  }
};
class ThrowingLogger : public libfreenect2::Logger
{
public:
  ThrowingLogger() { level_ = Debug; }
  void log(Level, const std::string &) override { throw std::runtime_error("logger fault"); }
};

int main()
{
  Recorder recorder;
  // Repeatedly queue work immediately after constructing the worker, then
  // destroy it without waiting explicitly. The pending packets must drain.
  for (unsigned i = 0; i < 100; ++i)
  {
    libfreenect2::AsyncPacketProcessor<TestPacket> async(&recorder);
    for (unsigned value : {1u, 2u})
    {
      TestPacket packet;
      async.allocateBuffer(packet, 1);
      if (!packet.memory || !packet.memory->data) return 1;
      packet.memory->data[0] = static_cast<unsigned char>(value);
      packet.memory->length = 1;
      packet.value = value;
      async.process(packet);
    }
    if (i % 2 == 0)
    {
      async.waitUntilIdle();
      if (recorder.count != (i + 1) * 2) return 3;
    }
  }
  if (!recorder.valid || recorder.count != 200 || recorder.sum != 300)
    return 2;
  // A decoder exception must stop that processor, release owned buffers and
  // wake waiters. A subsequent caller that raced with ready() is discarded.
  libfreenect2::setGlobalLogger(new ThrowingLogger);
  for (bool unknown : {false, true})
  {
    ThrowingRecorder fault;
    fault.unknown_exception = unknown;
    libfreenect2::AsyncPacketProcessor<TestPacket> async(&fault);
    TestPacket a, b;
    async.allocateBuffer(a, 1);
    async.allocateBuffer(b, 1);
    async.process(a);
    async.process(b);
    async.waitUntilIdle();
    if (async.good() || async.ready() || fault.count != 1 || fault.released != 2) return 4;
    // Both pool slots are reusable rather than stranded by the failure.
    async.allocateBuffer(a, 1);
    async.allocateBuffer(b, 1);
    if (!a.memory || !b.memory) return 5;
    async.releaseBuffer(a);
    async.releaseBuffer(b);
  }
  libfreenect2::setGlobalLogger(nullptr);
  bool rejected = false;
  try { libfreenect2::AsyncPacketProcessor<TestPacket> invalid(nullptr); }
  catch (const std::invalid_argument &) { rejected = true; }
  if (!rejected) return 6;
  std::cout << "Async packet dispatch, shutdown and exception recovery passed\n";
  return 0;
}
