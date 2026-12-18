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

/** @file depth_packet_stream_parser.cpp Parser for getting packets from the depth stream. */

#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/logging.h>
#include <cstring>

namespace libfreenect2
{

namespace
{
constexpr size_t subpacket_size = 512u * 424u * 11u / 8u;
constexpr uint32_t subpacket_count = 10;
constexpr uint32_t complete_mask = (1u << subpacket_count) - 1u;
}

DepthPacketStreamParser::DepthPacketStreamParser() :
    processor_(nullptr),
    buffer_size_(subpacket_count * subpacket_size),
    packet_{},
    work_buffer_{},
    processed_packets_(UINT32_MAX),
    current_sequence_(0),
    current_subsequence_(0)
{
  work_buffer_.data = new unsigned char[subpacket_size];
  work_buffer_.capacity = subpacket_size;
}

DepthPacketStreamParser::~DepthPacketStreamParser()
{
  if (processor_ && packet_.memory)
    processor_->releaseBuffer(packet_);
  delete[] work_buffer_.data;
}

void DepthPacketStreamParser::setPacketProcessor(BaseDepthPacketProcessor *processor)
{
  if (processor_)
  {
    processor_->waitUntilIdle();
    if (packet_.memory)
      processor_->releaseBuffer(packet_);
  }
  packet_ = {};
  processor_ = processor;
  work_buffer_.length = 0;
  current_sequence_ = 0;
  current_subsequence_ = 0;
  processed_packets_ = UINT32_MAX;
  if (processor_)
    processor_->allocateBuffer(packet_, buffer_size_);
}

void DepthPacketStreamParser::onDataLost()
{
  // Preserve the last dispatched-sequence accounting on a transport gap.
  // Discard the entire incomplete frame so stale planes cannot be combined.
  work_buffer_.length = 0;
  current_subsequence_ = 0;
}

bool DepthPacketStreamParser::ensureBuffer()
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

void DepthPacketStreamParser::onDataReceived(unsigned char* buffer, size_t in_length)
{
  if (!ensureBuffer())
    return;
  Buffer &wb = work_buffer_;
  if (in_length == 0)
  {
    // Synchronize to a subpacket boundary.
    wb.length = 0;
    return;
  }

  if (!buffer || wb.length > wb.capacity)
  {
    wb.length = 0;
    return;
  }

  DepthSubPacketFooter footer{};
  const size_t remaining = wb.capacity - wb.length;
  const bool footer_found = in_length == remaining + sizeof(footer);
  if (footer_found)
  {
    // Copy wire data into a real object instead of dereferencing a possibly
    // unaligned pointer into the USB buffer.
    in_length -= sizeof(footer);
    std::memcpy(&footer, buffer + in_length, sizeof(footer));
  }

  if (in_length > remaining)
  {
    LOG_DEBUG << "subpacket too large";
    wb.length = 0;
    return;
  }

  std::memcpy(wb.data + wb.length, buffer, in_length);
  wb.length += in_length;
  if (!footer_found)
    return;

  // Validate before any shift, offset calculation or frame bookkeeping.
  if (footer.length != subpacket_size || footer.length != wb.length ||
      footer.subsequence >= subpacket_count)
  {
    LOG_DEBUG << "invalid depth subpacket length or index";
    wb.length = 0;
    return;
  }

  if (current_sequence_ != footer.sequence)
  {
    if (current_subsequence_ == complete_mask)
    {
      if (processor_->ready())
      {
        packet_.sequence = current_sequence_;
        packet_.timestamp = footer.timestamp; // Preserve legacy timestamp convention.
        packet_.buffer = packet_.memory->data;
        packet_.buffer_length = buffer_size_;
        processor_->process(packet_);
        // The submitted buffer belongs to the processor now.
        packet_.memory = nullptr;
        processor_->allocateBuffer(packet_, buffer_size_);

        ++processed_packets_;
        if (processed_packets_ == 0)
          processed_packets_ = current_sequence_;
        const uint32_t diff = current_sequence_ - processed_packets_;
        constexpr uint32_t interval = 30;
        if ((current_sequence_ % interval == 0 && diff != 0) || diff >= interval)
        {
          LOG_INFO << diff << " packets were lost";
          processed_packets_ = current_sequence_;
        }
      }
      else
        LOG_DEBUG << "skipping depth packet";
    }
    else
      LOG_DEBUG << "not all subsequences received " << current_subsequence_;

    current_sequence_ = footer.sequence;
    current_subsequence_ = 0;
  }

  // Allocation can fail after dispatching a frame; do not dereference it.
  if (!packet_.memory || !packet_.memory->data || packet_.memory->capacity < buffer_size_)
  {
    wb.length = 0;
    return;
  }

  Buffer &fb = *packet_.memory;
  const size_t offset = static_cast<size_t>(footer.subsequence) * subpacket_size;
  if (offset <= fb.capacity && subpacket_size <= fb.capacity - offset)
  {
    std::memcpy(fb.data + offset, wb.data, subpacket_size);
    // Mark only successfully copied subpackets as received.
    current_subsequence_ |= (1u << footer.subsequence);
  }
  else
    LOG_DEBUG << "front buffer too short";

  wb.length = 0;
}

} /* namespace libfreenect2 */
