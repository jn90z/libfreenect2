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

/** @file frame_listener_impl.cpp Implementation classes for frame listeners. */

#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/threading.h>
#include <limits>
#include <new>
#include <stdexcept>

namespace libfreenect2
{

Frame::Frame(size_t width, size_t height, size_t bytes_per_pixel, unsigned char *data_) :
  width(width),
  height(height),
  bytes_per_pixel(bytes_per_pixel),
  data(data_),
  timestamp(0),
  sequence(0),
  exposure(0.f),
  gain(0.f),
  gamma(0.f),
  status(0),
  format(Frame::Invalid),
  rawdata(NULL)
{
  if (data_)
    return;
  const size_t alignment = 64;
  // Reject unrepresentable allocation sizes before multiplication or padding.
  const size_t maximum = (std::numeric_limits<size_t>::max)();
  if (height != 0 && width > maximum / height)
    throw std::bad_array_new_length();
  const size_t pixels = width * height;
  if (bytes_per_pixel != 0 && pixels > (maximum - alignment) / bytes_per_pixel)
    throw std::bad_array_new_length();
  const size_t space = pixels * bytes_per_pixel + alignment;
  rawdata = new unsigned char[space];
  uintptr_t ptr = reinterpret_cast<uintptr_t>(rawdata);
  uintptr_t aligned = (ptr - 1u + alignment) & -alignment;
  data = reinterpret_cast<unsigned char *>(aligned);
}

Frame::Frame(size_t width, size_t height, size_t bytes_per_pixel, unsigned char *data_, Format format_) :
  Frame(width, height, bytes_per_pixel, data_)
{
  format = format_;
}

Frame::~Frame()
{
  delete[] rawdata;
}

FrameListener::~FrameListener() {}

/** Implementation class for synchronizing different types of frames. */
class SyncMultiFrameListenerImpl
{
public:
  libfreenect2::mutex mutex_;
  libfreenect2::condition_variable condition_;
  FrameMap next_frame_;

  const unsigned int subscribed_frame_types_;
  const bool buffer_pending_;
  unsigned int ready_frame_types_ = 0;
  bool current_frame_released_ = true;

  SyncMultiFrameListenerImpl(unsigned int frame_types, SyncMultiFrameListener::Buffering buffering) :
    subscribed_frame_types_(frame_types),
    buffer_pending_(buffering == SyncMultiFrameListener::Buffering::OnePendingSet)
  {
    constexpr unsigned valid_types = Frame::Color | Frame::Ir | Frame::Depth;
    if (!frame_types || (frame_types & ~valid_types))
      throw std::invalid_argument("Invalid frame listener subscription");
  }

  bool hasNewFrame() const
  {
    return current_frame_released_ && ready_frame_types_ == subscribed_frame_types_;
  }

  void take(FrameMap &frame)
  {
    // Empty output map required. Swap map nodes rather than copying them
    // and allocating while holding the producer/consumer mutex.
    frame.swap(next_frame_);
    ready_frame_types_ = 0;
    current_frame_released_ = false;
  }
};

SyncMultiFrameListener::SyncMultiFrameListener(unsigned int frame_types) :
    SyncMultiFrameListener(frame_types, Buffering::DropWhileBusy)
{
}

SyncMultiFrameListener::SyncMultiFrameListener(unsigned int frame_types, Buffering buffering) :
    impl_(new SyncMultiFrameListenerImpl(frame_types, buffering))
{
}

SyncMultiFrameListener::~SyncMultiFrameListener()
{
  // Producers must be stopped before destruction. The consumer owns any
  // outstanding delivered map; only destroy frames retained by the listener.
  for (auto &entry : impl_->next_frame_) delete entry.second;
  delete impl_;
}

bool SyncMultiFrameListener::hasNewFrame() const
{
  libfreenect2::unique_lock l(impl_->mutex_);
  return impl_->hasNewFrame();
}

bool SyncMultiFrameListener::waitForNewFrame(FrameMap &frame, int milliseconds)
{
  if (!frame.empty()) return false;
#ifdef LIBFREENECT2_THREADING_STDLIB
  libfreenect2::unique_lock l(impl_->mutex_);
  auto predicate = [this]{ return impl_->hasNewFrame(); };
  if (!impl_->condition_.wait_for(l, std::chrono::milliseconds(milliseconds), predicate)) return false;
  impl_->take(frame);
  return true;
#else
  waitForNewFrame(frame);
  return true;
#endif // LIBFREENECT2_THREADING_STDLIB
}

void SyncMultiFrameListener::waitForNewFrame(FrameMap &frame)
{
  if (!frame.empty()) throw std::invalid_argument("Release frame map before waiting");
  libfreenect2::unique_lock l(impl_->mutex_);
  while (!impl_->hasNewFrame())
  {
    WAIT_CONDITION(impl_->condition_, impl_->mutex_, l)
  }
  impl_->take(frame);
}

void SyncMultiFrameListener::release(FrameMap &frame)
{
  if (frame.empty()) return;
  for (auto &entry : frame) delete entry.second;
  frame.clear();
  {
    libfreenect2::lock_guard l(impl_->mutex_);
    impl_->current_frame_released_ = true;
  }
  impl_->condition_.notify_one(); // a buffered set may now be consumable
}

bool SyncMultiFrameListener::onNewFrame(Frame::Type type, Frame *frame)
{
  if (!frame || (type != Frame::Color && type != Frame::Depth && type != Frame::Ir) ||
      (impl_->subscribed_frame_types_ & type) == 0) return false;

  {
    libfreenect2::lock_guard l(impl_->mutex_);
    if (!impl_->current_frame_released_ && !impl_->buffer_pending_) return false;

    if (impl_->buffer_pending_)
    {
      // Keep one completed pending set stable until the consumer takes it.
      if (impl_->ready_frame_types_ == impl_->subscribed_frame_types_) return false;
      if (type == Frame::Ir || type == Frame::Depth)
      {
        const Frame::Type paired_type = type == Frame::Ir ? Frame::Depth : Frame::Ir;
        const auto paired = impl_->next_frame_.find(paired_type);
        if (paired != impl_->next_frame_.end() &&
            (paired->second->sequence != frame->sequence || paired->second->timestamp != frame->timestamp))
        {
          delete paired->second;
          impl_->next_frame_.erase(paired);
          impl_->ready_frame_types_ &= ~static_cast<unsigned>(paired_type);
        }
      }
    }

    const auto it = impl_->next_frame_.find(type);
    if (it != impl_->next_frame_.end())
    {
      delete it->second;
      it->second = frame;
    }
    else impl_->next_frame_.emplace(type, frame);

    impl_->ready_frame_types_ |= type;
  }
  impl_->condition_.notify_one();
  return true;
}

} /* namespace libfreenect2 */
