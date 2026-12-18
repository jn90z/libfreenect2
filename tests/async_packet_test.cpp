#include <libfreenect2/async_packet_processor.h>
#include <iostream>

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
  std::cout << "Async packet dispatch and shutdown passed\n";
  return 0;
}
