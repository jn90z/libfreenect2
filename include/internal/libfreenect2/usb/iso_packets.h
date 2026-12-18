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

#ifndef LIBFREENECT2_ISO_PACKETS_H
#define LIBFREENECT2_ISO_PACKETS_H

#include <libusb.h>
#include <libfreenect2/data_callback.h>

namespace libfreenect2
{
namespace usb
{

// Packet slots occupy their requested length even when a packet fails or
// returns fewer bytes than requested. Never pass a failed slot to the parser.
inline void dispatchIsoPackets(const libusb_transfer &transfer, DataCallback *callback)
{
  if (!callback) return;
  if (transfer.status != LIBUSB_TRANSFER_COMPLETED || !transfer.buffer ||
      transfer.length < 0 || transfer.num_iso_packets < 0)
  {
    callback->onDataLost();
    return;
  }
  size_t offset = 0;
  const size_t capacity = static_cast<size_t>(transfer.length);
  for (int i = 0; i < transfer.num_iso_packets; ++i)
  {
    const auto &packet = transfer.iso_packet_desc[i];
    if (packet.length > capacity - offset)
    {
      callback->onDataLost();
      return;
    }
    if (packet.status == LIBUSB_TRANSFER_COMPLETED && packet.actual_length <= packet.length)
      callback->onDataReceived(transfer.buffer + offset, packet.actual_length);
    else
      callback->onDataLost();
    offset += packet.length;
  }
}

} // namespace usb
} // namespace libfreenect2
#endif
