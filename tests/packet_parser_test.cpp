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

int main()
{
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
  }
  // More than two unconfigured parser instances can coexist without
  // exhausting a shared no-op buffer pool.
  std::vector<std::unique_ptr<RgbPacketStreamParser>> parsers;
  for (int i = 0; i < 4; ++i)
    parsers.emplace_back(std::make_unique<RgbPacketStreamParser>());
  std::cout << "RGB and depth parser regression tests passed\n";
  return 0;
}
