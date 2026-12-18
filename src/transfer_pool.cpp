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

/** @file transfer_pool.cpp Data transfer implementation. */

#include <libfreenect2/usb/transfer_pool.h>
#include <libfreenect2/logging.h>
#include <libfreenect2/usb/iso_packets.h>
#include <algorithm>
#include <limits>
#include <new>
#include <stdexcept>

#define WRITE_LIBUSB_ERROR(__RESULT) libusb_error_name(__RESULT) << " " << libusb_strerror((libusb_error)__RESULT)

namespace libfreenect2
{
namespace usb
{

TransferPool::TransferPool(libusb_device_handle* device_handle, unsigned char device_endpoint) :
    callback_(0),
    device_handle_(device_handle),
    device_endpoint_(device_endpoint),
    buffer_(0),
    buffer_size_(0),
    enable_submit_(false)
{
}

TransferPool::~TransferPool()
{
  deallocate();
}

void TransferPool::enableSubmission()
{
  libfreenect2::lock_guard lock(state_mutex_);
  enable_submit_ = true;
}

void TransferPool::disableSubmission()
{
  libfreenect2::lock_guard lock(state_mutex_);
  enable_submit_ = false;
}

bool TransferPool::enabled()
{
  libfreenect2::lock_guard lock(state_mutex_);
  return enable_submit_;
}

void TransferPool::deallocate()
{
  // No buffer or transfer may be freed until all submitted callbacks exit.
  cancel();
  for(TransferQueue::iterator it = transfers_.begin(); it != transfers_.end(); ++it)
  {
    libusb_free_transfer(it->transfer);
  }
  transfers_.clear();

  if(buffer_ != 0)
  {
    delete[] buffer_;
    buffer_ = 0;
  }
  buffer_size_ = 0;
}

bool TransferPool::submit()
{
  libfreenect2::lock_guard lock(state_mutex_);
  if(!enable_submit_)
  {
    LOG_WARNING << "transfer submission disabled!";
    return false;
  }

  size_t failcount = 0;
  for(size_t i = 0; i < transfers_.size(); ++i)
  {
    libusb_transfer *transfer = transfers_[i].transfer;
    if (!transfers_[i].stopped)
      continue;
    transfers_[i].stopped = false;

    int r = libusb_submit_transfer(transfer);

    if(r != LIBUSB_SUCCESS)
    {
      LOG_ERROR << "failed to submit transfer: " << WRITE_LIBUSB_ERROR(r);
      transfers_[i].stopped = true;
      failcount++;
    }
  }

  if (failcount == transfers_.size())
  {
    LOG_ERROR << "all submissions failed. Try debugging with environment variable: LIBUSB_DEBUG=3.";
    return false;
  }

  return true;
}

void TransferPool::cancel()
{
  libfreenect2::unique_lock lock(state_mutex_);
  // Prevent a completion callback from resubmitting after cancellation begins.
  enable_submit_ = false;
  for (Transfer &entry : transfers_)
  {
    if (entry.stopped)
      continue;
    const int result = libusb_cancel_transfer(entry.transfer);
    if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_NOT_FOUND)
      LOG_ERROR << "failed to cancel transfer: " << WRITE_LIBUSB_ERROR(result);
  }

  const auto all_stopped = [this] {
    return std::all_of(transfers_.begin(), transfers_.end(),
                      [](const Transfer &entry) { return entry.stopped; });
  };
  // NOT_FOUND can mean a completion callback is already queued/running.
  // Wait for acknowledgement, not just cancellation's return code.
  while (!stopped_cond_.wait_for(lock, chrono::seconds(1), all_stopped))
    LOG_INFO << "waiting for transfer cancellation";
}

void TransferPool::setCallback(DataCallback *callback)
{
  callback_ = callback;
}

bool TransferPool::allocateTransfers(size_t num_transfers, size_t transfer_size)
{
  if (!transfers_.empty() || buffer_ || num_transfers == 0 || transfer_size == 0 ||
      transfer_size > static_cast<size_t>((std::numeric_limits<int>::max)()) ||
      num_transfers > (std::numeric_limits<size_t>::max)() / transfer_size)
  {
    LOG_ERROR << "invalid transfer pool dimensions";
    return false;
  }
  try
  {
    transfers_.reserve(num_transfers);
    buffer_size_ = num_transfers * transfer_size;
    buffer_ = new unsigned char[buffer_size_];
  }
  catch (const std::bad_alloc &)
  {
    LOG_ERROR << "unable to allocate transfer pool";
    deallocate();
    return false;
  }
  catch (const std::length_error &)
  {
    LOG_ERROR << "transfer pool count too large";
    deallocate();
    return false;
  }

  unsigned char *ptr = buffer_;
  for (size_t i = 0; i < num_transfers; ++i)
  {
    libusb_transfer *transfer = allocateTransfer();
    if (!transfer)
    {
      LOG_ERROR << "unable to allocate libusb transfer";
      deallocate();
      return false;
    }
    fillTransfer(transfer);
    transfers_.emplace_back(transfer, this);

    transfer->dev_handle = device_handle_;
    transfer->endpoint = device_endpoint_;
    transfer->buffer = ptr;
    transfer->length = static_cast<int>(transfer_size);
    transfer->timeout = 1000;
    transfer->callback = &TransferPool::onTransferCompleteStatic;
    transfer->user_data = &transfers_.back();
    ptr += transfer_size;
  }
  return true;
}

void LIBUSB_CALL TransferPool::onTransferCompleteStatic(libusb_transfer* transfer)
{
  TransferPool::Transfer *t = reinterpret_cast<TransferPool::Transfer*>(transfer->user_data);
  t->pool->onTransferComplete(t);
}

void TransferPool::onTransferComplete(TransferPool::Transfer* t)
{
  const auto status = t->transfer->status;
  {
    libfreenect2::lock_guard lock(state_mutex_);
    if (!enable_submit_ || status == LIBUSB_TRANSFER_CANCELLED ||
        status == LIBUSB_TRANSFER_NO_DEVICE)
    {
      t->stopped = true;
      stopped_cond_.notify_all();
      return;
    }
  }

  // Do not hold the submission lock while processing the payload.
  bool callback_failed = false;
  try { processTransfer(t->transfer); }
  catch (const std::exception &ex)
  {
    callback_failed = true;
    try { LOG_ERROR << "USB data callback failed: " << ex.what(); } catch (...) {}
  }
  catch (...)
  {
    callback_failed = true;
    try { LOG_ERROR << "USB data callback failed"; } catch (...) {}
  }
  if (callback_failed && callback_)
  {
    try { callback_->onDataLost(); } catch (...) {}
  }

  libfreenect2::lock_guard lock(state_mutex_);
  // Never unwind through the libusb C callback or leave cancellation waiting.
  if (callback_failed) enable_submit_ = false;
  if (enable_submit_)
  {
    const int result = libusb_submit_transfer(t->transfer);
    if (result == LIBUSB_SUCCESS)
      return;
    LOG_ERROR << "failed to submit transfer: " << WRITE_LIBUSB_ERROR(result);
  }
  t->stopped = true;
  stopped_cond_.notify_all();
}

BulkTransferPool::BulkTransferPool(libusb_device_handle* device_handle, unsigned char device_endpoint) :
    TransferPool(device_handle, device_endpoint)
{
}

BulkTransferPool::~BulkTransferPool()
{
  deallocate();
}

bool BulkTransferPool::allocate(size_t num_transfers, size_t transfer_size)
{
  return allocateTransfers(num_transfers, transfer_size);
}

libusb_transfer* BulkTransferPool::allocateTransfer()
{
  return libusb_alloc_transfer(0);
}

void BulkTransferPool::fillTransfer(libusb_transfer* transfer)
{
  transfer->type = LIBUSB_TRANSFER_TYPE_BULK;
}

void BulkTransferPool::processTransfer(libusb_transfer* transfer)
{
  if (transfer->status != LIBUSB_TRANSFER_COMPLETED || transfer->actual_length < 0 ||
      transfer->actual_length > transfer->length || !transfer->buffer)
  {
    if (callback_) callback_->onDataLost();
    return;
  }

  if(callback_)
    callback_->onDataReceived(transfer->buffer, transfer->actual_length);
}

IsoTransferPool::IsoTransferPool(libusb_device_handle* device_handle, unsigned char device_endpoint) :
    TransferPool(device_handle, device_endpoint),
    num_packets_(0),
    packet_size_(0)
{
}

IsoTransferPool::~IsoTransferPool()
{
  deallocate();
}

bool IsoTransferPool::allocate(size_t num_transfers, size_t num_packets, size_t packet_size)
{
  const size_t max_length = static_cast<size_t>((std::numeric_limits<int>::max)());
  if (num_packets == 0 || packet_size == 0 || num_packets > max_length / packet_size)
  {
    LOG_ERROR << "invalid isochronous transfer dimensions";
    return false;
  }
  num_packets_ = num_packets;
  packet_size_ = packet_size;
  return allocateTransfers(num_transfers, num_packets_ * packet_size_);
}

libusb_transfer* IsoTransferPool::allocateTransfer()
{
  return libusb_alloc_transfer(static_cast<int>(num_packets_));
}

void IsoTransferPool::fillTransfer(libusb_transfer* transfer)
{
  transfer->type = LIBUSB_TRANSFER_TYPE_ISOCHRONOUS;
  transfer->num_iso_packets = static_cast<int>(num_packets_);

  libusb_set_iso_packet_lengths(transfer, static_cast<unsigned int>(packet_size_));
}

void IsoTransferPool::processTransfer(libusb_transfer* transfer)
{
  dispatchIsoPackets(*transfer, callback_);
}

} /* namespace usb */
} /* namespace libfreenect2 */

