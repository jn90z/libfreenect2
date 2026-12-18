#include <libfreenect2/async_packet_processor.h>
#include <iostream>
#include <stdexcept>
#include <atomic>
#include <thread>
#include <chrono>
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

class ControlRecorder : public Recorder
{
public:
  std::atomic<bool> active{false}, entered{false}, proceed{false};
  unsigned generation = 0;
  unsigned observed = 0;
  void process(const TestPacket &packet) override
  {
    active = true;
    entered = true;
    while (!proceed) std::this_thread::yield();
    observed = generation;
    Recorder::process(packet);
    active = false;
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
  // A control-thread update must wait for a running decode and exclude
  // a second decode until the update has finished.
  {
    ControlRecorder control;
    libfreenect2::AsyncPacketProcessor<TestPacket> async(&control);
    auto submit = [&](unsigned value) {
      TestPacket packet;
      async.allocateBuffer(packet, 1);
      packet.memory->length = 1;
      packet.memory->data[0] = static_cast<unsigned char>(value);
      packet.value = value;
      async.process(packet);
    };
    submit(1);
    while (!control.entered) std::this_thread::yield();
    std::atomic<bool> action_started{false}, action_finished{false};
    bool overlapped = false;
    std::thread update([&] {
      action_started = true;
      async.withIdleProcessor([&] {
        overlapped = control.active.load();
        control.generation = 1;
        action_finished = true;
      });
    });
    while (!action_started) std::this_thread::yield();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const bool finished_too_soon = action_finished.load();
    control.proceed = true;
    update.join();
    if (finished_too_soon || overlapped || control.observed != 0 || !action_finished) return 7;
    try { async.withIdleProcessor([] { throw std::runtime_error("configuration fault"); }); }
    catch (const std::runtime_error &) {}
    const auto ready_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (!async.ready() && std::chrono::steady_clock::now() < ready_deadline) std::this_thread::yield();
    if (!async.ready()) return 8;
    submit(2);
    async.waitUntilIdle();
    if (control.observed != 1 || control.count != 2 || !control.valid) return 9;
  }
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
