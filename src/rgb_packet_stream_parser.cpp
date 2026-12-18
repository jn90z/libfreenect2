/*
 * This file is part of the OpenKinect Project. http://www.openkinect.org
 *
 * Copyright (c) 2014 individual OpenKinect contributors. See the CONTRIB file
 * for details.
 *
 * This code is licensed to you under the terms of the Apache License, version
 * 2.0, or, at your option, the terms of the GNU General Public License,
 * version 2.0. See the APACHE20 and GPL2 files for the text of the licenses,
 * or the following URLs:
 * http://www.apache.org/licenses/LICENSE-2.0
 * http://www.gnu.org/licenses/gpl-2.0.txt
 *
 * If you redistribute this file in source form, modified or unmodified, you
 * may:
 *   1) Leave this header intact and distribute it under the same terms,
 *      accompanying it with the APACHE20 and GPL20 files, or
 *   2) Delete the Apache 2.0 clause and accompany it with the GPL2 file, or
 *   3) Delete the GPL v2 clause and accompany it with the APACHE20 file
 * In all cases you must keep the copyright notice intact and include a copy
 * of the CONTRIB file.
 *
 * Binary distributions must follow the binary distribution requirements of
 * either License.
 */

/** @file rgb_packet_stream_parser.cpp Parser implementation for retrieving JPEG data from a stream. */

#include <libfreenect2/config.h>
#include <libfreenect2/rgb_packet_stream_parser.h>
#include <libfreenect2/logging.h>
#include <cstring>

namespace libfreenect2
{


LIBFREENECT2_PACK(struct RawRgbPacket
{
  uint32_t sequence;
  uint32_t magic_header; // is 'BBBB' equal 0x42424242

});

// starting from JPEG EOI: 0xff 0xd9
// char pad_0xa5[]; //0-3 bytes alignment of 0xa5
// char filler[filler_length] = "ZZZZ...";
LIBFREENECT2_PACK(struct RgbPacketFooter {
  uint32_t magic_header; // is '9999' equal 0x39393939
  uint32_t sequence;
  uint32_t filler_length;
  uint32_t unknown1; // seems 0 always
  uint32_t unknown2; // seems 0 always
  uint32_t timestamp;
  float exposure; // ? ranges from 0.5 to about 60.0 with powerfull light at camera or totally covered
  float gain; // ? ranges from 1.0 when camera is clear to 1.5 when camera is covered.
  uint32_t magic_footer; // is 'BBBB' equal 0x42424242
  uint32_t packet_size;
  float gamma; // ranges from 1.0f to about 6.4 when camera is fully covered
  uint32_t unknown4[3]; // seems to be 0 all the time.
});

RgbPacketStreamParser::RgbPacketStreamParser() :
    buffer_size_(2 * 1024 * 1024),
    packet_{},
    processor_(nullptr)
{
}

RgbPacketStreamParser::~RgbPacketStreamParser()
{
  if (processor_ && packet_.memory)
    processor_->releaseBuffer(packet_);
}

void RgbPacketStreamParser::setPacketProcessor(BaseRgbPacketProcessor *processor)
{
  if (processor_)
  {
    processor_->waitUntilIdle();
    if (packet_.memory)
      processor_->releaseBuffer(packet_);
  }
  packet_ = {};
  processor_ = processor;
  if (processor_)
    processor_->allocateBuffer(packet_, buffer_size_);
}

void RgbPacketStreamParser::onDataLost()
{
  if (packet_.memory)
    packet_.memory->length = 0;
}

bool RgbPacketStreamParser::ensureBuffer()
{
  if (!processor_) return false;
  if (packet_.memory && packet_.memory->data && packet_.memory->capacity >= buffer_size_)
    return true;
  // A transient allocation failure must not permanently stall the stream.
  if (packet_.memory)
    processor_->releaseBuffer(packet_);
  onDataLost();
  processor_->allocateBuffer(packet_, buffer_size_);
  return packet_.memory && packet_.memory->data && packet_.memory->capacity >= buffer_size_;
}

void RgbPacketStreamParser::onDataReceived(unsigned char* buffer, size_t length)
{
  if (length == 0 || !ensureBuffer())
    return;

  Buffer &fb = *packet_.memory;
  if (!buffer || fb.length > fb.capacity || length > fb.capacity - fb.length)
  {
    LOG_INFO << "RGB packet exceeds buffer capacity";
    fb.length = 0;
    return;
  }

  std::memcpy(fb.data + fb.length, buffer, length);
  fb.length += length;

  constexpr size_t overhead = sizeof(RawRgbPacket) + sizeof(RgbPacketFooter);
  if (fb.length <= overhead)
    return;

  RgbPacketFooter footer{};
  std::memcpy(&footer, fb.data + fb.length - sizeof(footer), sizeof(footer));
  if (footer.magic_header != 0x39393939 || footer.magic_footer != 0x42424242)
    return;

  // A full valid packet may follow the tail of a dropped packet. Locate
  // its header using the bounded footer size rather than assuming offset 0.
  if (footer.packet_size <= overhead || footer.packet_size > fb.length)
  {
    fb.length = 0;
    return;
  }
  const size_t start = fb.length - footer.packet_size;
  RawRgbPacket header{};
  std::memcpy(&header, fb.data + start, sizeof(header));
  if (header.magic_header != 0x42424242 || header.sequence != footer.sequence)
  {
    LOG_INFO << "packetsize or sequence doesn't match!";
    fb.length = 0;
    return;
  }

  const size_t payload = footer.packet_size - overhead;
  if (footer.filler_length > payload)
  {
    LOG_INFO << "not enough space for packet filler!";
    fb.length = 0;
    return;
  }

  unsigned char *jpeg = fb.data + start + sizeof(header);
  const size_t length_no_filler = payload - footer.filler_length;
  if (length_no_filler < 2 || jpeg[0] != 0xff || jpeg[1] != 0xd8)
  {
    fb.length = 0;
    return;
  }
  size_t jpeg_length = 0;
  // Check for JPEG EOI within zero to three trailing alignment bytes.
  for (size_t i = 0; i < 4 && length_no_filler >= i + 2; ++i)
  {
    const size_t eoi = length_no_filler - i;
    if (jpeg[eoi - 2] == 0xff && jpeg[eoi - 1] == 0xd9)
    {
      jpeg_length = eoi;
      break;
    }
  }

  if (jpeg_length == 0)
  {
    LOG_INFO << "no JPEG detected!";
    fb.length = 0;
    return;
  }

  if (!processor_->ready())
  {
    LOG_DEBUG << "skipping rgb packet!";
    fb.length = 0;
    return;
  }

  packet_.sequence = header.sequence;
  packet_.timestamp = footer.timestamp;
  packet_.exposure = footer.exposure;
  packet_.gain = footer.gain;
  packet_.gamma = footer.gamma;
  packet_.jpeg_buffer = jpeg;
  packet_.jpeg_buffer_length = jpeg_length;
  processor_->process(packet_);
  packet_.memory = nullptr;
  processor_->allocateBuffer(packet_, buffer_size_);
  if (packet_.memory)
    packet_.memory->length = 0;
}

} /* namespace libfreenect2 */
