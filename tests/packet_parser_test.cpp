#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/rgb_packet_stream_parser.h>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>

using namespace libfreenect2;

constexpr size_t image_size = 512u * 424u * 11u / 8u;

class DepthRecorder : public BaseDepthPacketProcessor
{
public:
  unsigned count = 0;
  bool valid = true;
  uint32_t sequence = 0;
  bool fail_allocation = false;

  void allocateBuffer(DepthPacket &packet, size_t size) override
  {
    if (fail_allocation)
      packet.memory = nullptr;
    else
      BaseDepthPacketProcessor::allocateBuffer(packet, size);
  }

  void process(const DepthPacket &packet) override
  {
    ++count;
    sequence = packet.sequence;
    if (packet.buffer_length != 10 * image_size)
      valid = false;
    else
      for (size_t i = 0; i < 10; ++i)
        if (packet.buffer[i * image_size] != i ||
            packet.buffer[(i + 1) * image_size - 1] != i)
          valid = false;
    // These recorders consume packets synchronously and return ownership.
    DepthPacket consumed = packet;
    releaseBuffer(consumed);
  }
};

class RgbRecorder : public BaseRgbPacketProcessor
{
public:
  unsigned count = 0;
  bool valid = true;
  bool fail_next_allocation = false;

  void allocateBuffer(RgbPacket &packet, size_t size) override
  {
    if (fail_next_allocation)
      packet.memory = nullptr;
    else
      BaseRgbPacketProcessor::allocateBuffer(packet, size);
  }

  void process(const RgbPacket &packet) override
  {
    ++count;
    const unsigned char jpeg[] = {0xff, 0xd8, 0x42, 0xff, 0xd9};
    if (packet.sequence != 42 || packet.timestamp != 123 ||
        packet.jpeg_buffer_length != sizeof(jpeg) ||
        std::memcmp(packet.jpeg_buffer, jpeg, sizeof(jpeg)) != 0)
      valid = false;
    RgbPacket consumed = packet;
    releaseBuffer(consumed);
  }
};

static void sendDepth(DepthPacketStreamParser &parser, uint32_t sequence,
                      uint32_t index, uint32_t length)
{
  DepthSubPacketFooter footer{};
  footer.sequence = sequence;
  footer.subsequence = index;
  footer.length = length;
  std::vector<unsigned char> bytes(image_size + sizeof(footer),
                                    static_cast<unsigned char>(index));
  std::memcpy(bytes.data() + image_size, &footer, sizeof(footer));
  // Force a split transfer, including an unaligned footer address.
  parser.onDataReceived(bytes.data(), 101);
  parser.onDataReceived(bytes.data() + 101, bytes.size() - 101);
}

static void put32(std::vector<unsigned char> &bytes, size_t offset, uint32_t value)
{
  std::memcpy(bytes.data() + offset, &value, sizeof(value));
}

static std::vector<unsigned char> makeRgb()
{
  constexpr size_t footer_size = 14 * 4;
  std::vector<unsigned char> bytes(8 + 6 + footer_size, 0);
  put32(bytes, 0, 42);
  put32(bytes, 4, 0x42424242);
  const unsigned char jpeg[] = {0xff, 0xd8, 0x42, 0xff, 0xd9};
  std::memcpy(bytes.data() + 8, jpeg, sizeof(jpeg));
  bytes[13] = 0xa5;
  const size_t footer = bytes.size() - footer_size;
  put32(bytes, footer, 0x39393939);
  put32(bytes, footer + 4, 42);
  put32(bytes, footer + 20, 123);
  put32(bytes, footer + 32, 0x42424242);
  put32(bytes, footer + 36, static_cast<uint32_t>(bytes.size()));
  return bytes;
}

class FlakyAllocator : public Allocator
{
public:
  unsigned count = 0;
  Buffer *allocate(size_t size) override
  {
    ++count;
    return new Buffer{size, 0, count == 1 ? nullptr : new unsigned char[size], this};
  }
  void free(Buffer *b) override
  {
    if (b) { delete[] b->data; delete b; }
  }
};

int main()
{
  // A failed backing allocation must be retried, and a free slot can grow
  // while another slot remains checked out.
  PoolAllocator pool(new FlakyAllocator);
  auto *failed = pool.allocate(16);
  if (failed->data) return 14;
  pool.free(failed);
  auto *recovered = pool.allocate(16);
  if (!recovered->data || recovered->capacity < 16) return 15;
  auto *other = pool.allocate(8);
  other->data[0] = 0x42;
  pool.free(recovered);
  auto *grown = pool.allocate(64);
  if (!grown->data || grown->capacity < 64 || other->data[0] != 0x42) return 16;
  pool.free(grown);
  pool.free(other);
  DepthRecorder depth;
  RgbRecorder rgb;
  {
    DepthPacketStreamParser parser;
    parser.setPacketProcessor(&depth);
    unsigned char byte = 0;
    parser.onDataReceived(&byte, (std::numeric_limits<size_t>::max)());
    sendDepth(parser, 1, 10, image_size);
    sendDepth(parser, 1, 32, image_size);
    sendDepth(parser, 1, UINT32_MAX, image_size);
    sendDepth(parser, 1, 0, UINT32_MAX);
    // A malformed index/length must not count toward a completed frame.
    for (uint32_t i = 1; i < 10; ++i)
      sendDepth(parser, 1, i, image_size);
    for (uint32_t i = 0; i < 10; ++i)
      sendDepth(parser, 2, i, image_size);
    if (depth.count != 0) return 1;
    sendDepth(parser, 3, 0, image_size);
    if (!depth.valid || depth.count != 1 || depth.sequence != 2) return 2;
    // A transport gap cannot join pre-loss and post-loss subpackets.
    for (uint32_t i = 1; i < 5; ++i) sendDepth(parser, 3, i, image_size);
    parser.onDataLost();
    for (uint32_t i = 5; i < 10; ++i) sendDepth(parser, 3, i, image_size);
    for (uint32_t i = 0; i < 10; ++i) sendDepth(parser, 4, i, image_size);
    if (depth.count != 1) return 7;
    sendDepth(parser, 5, 0, image_size);
    if (depth.count != 2 || depth.sequence != 4 || !depth.valid) return 8;
    // Stopping and restarting may repeat a sequence number.
    parser.waitUntilIdle();
    for (uint32_t i = 1; i < 10; ++i) sendDepth(parser, 5, i, image_size);
    sendDepth(parser, 6, 0, image_size);
    if (depth.count != 2) return 9;
    // Recover from a failed initial allocation as well as a failed replacement.
    parser.setPacketProcessor(nullptr);
    depth.fail_allocation = true;
    parser.setPacketProcessor(&depth);
    sendDepth(parser, 7, 0, image_size);
    depth.fail_allocation = false;
    for (uint32_t i = 0; i < 10; ++i) sendDepth(parser, 8, i, image_size);
    depth.fail_allocation = true;
    sendDepth(parser, 9, 0, image_size);
    if (depth.count != 3 || depth.sequence != 8) return 17;
    depth.fail_allocation = false;
    for (uint32_t i = 0; i < 10; ++i) sendDepth(parser, 10, i, image_size);
    sendDepth(parser, 11, 0, image_size);
    if (depth.count != 4 || depth.sequence != 10 || !depth.valid) return 18;
    // The parser must return its currently owned buffer when detached.
    parser.setPacketProcessor(nullptr);
  }

  {
    RgbPacketStreamParser parser;
    parser.setPacketProcessor(&rgb);
    auto valid = makeRgb();
    auto malformed = valid;
    unsigned char byte = 0;
    parser.onDataReceived(valid.data(), 3);
    parser.onDataReceived(&byte, (std::numeric_limits<size_t>::max)());
    // Invalid filler length.
    put32(malformed, malformed.size() - 56 + 8, UINT32_MAX);
    parser.onDataReceived(malformed.data(), malformed.size());
    // Mismatched sequence.
    malformed = valid;
    put32(malformed, malformed.size() - 56 + 4, 43);
    parser.onDataReceived(malformed.data(), malformed.size());
    // Missing end marker.
    malformed = valid;
    malformed[12] = 0;
    parser.onDataReceived(malformed.data(), malformed.size());
    if (rgb.count != 0) return 3;
    parser.onDataReceived(valid.data(), 9);
    parser.onDataReceived(valid.data() + 9, valid.size() - 9);
    if (!rgb.valid || rgb.count != 1) return 4;
    rgb.fail_next_allocation = true;
    parser.onDataReceived(valid.data(), valid.size());
    if (rgb.count != 2) return 5;
    // A failed replacement allocation must not cause a null dereference.
    parser.onDataReceived(valid.data(), valid.size());
    if (rgb.count != 2) return 6;
    rgb.fail_next_allocation = false;
    parser.onDataReceived(valid.data(), valid.size());
    if (rgb.count != 3 || !rgb.valid) return 10;
    // Reject invalid start markers even if all footer fields are valid.
    malformed = valid;
    malformed[4] = 0;
    parser.onDataReceived(malformed.data(), malformed.size());
    malformed = valid;
    malformed[8] = 0;
    parser.onDataReceived(malformed.data(), malformed.size());
    if (rgb.count != 3) return 11;
    // A transport gap invalidates a partial packet.
    parser.onDataReceived(valid.data(), 9);
    parser.onDataLost();
    parser.onDataReceived(valid.data() + 9, valid.size() - 9);
    if (rgb.count != 3) return 12;
    // Resync to a valid packet after an orphaned tail.
    unsigned char junk[] = {1,2,3,4,5};
    parser.onDataReceived(junk, sizeof(junk));
    parser.onDataReceived(valid.data(), valid.size());
    if (rgb.count != 4 || !rgb.valid) return 13;
  }
  // More than two unconfigured parser instances can coexist without
  // exhausting a shared no-op buffer pool.
  std::vector<std::unique_ptr<RgbPacketStreamParser>> parsers;
  for (int i = 0; i < 4; ++i)
    parsers.emplace_back(std::make_unique<RgbPacketStreamParser>());
  std::cout << "RGB and depth parser regression tests passed\n";
  return 0;
}
