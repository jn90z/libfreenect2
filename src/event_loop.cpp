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

/** @file event_loop.cpp Event handling. */

#include <libfreenect2/usb/event_loop.h>
#include <libfreenect2/logging.h>

#include <libusb.h>
#ifdef _WIN32
#include <winsock.h>
#else
#include <sys/time.h>
#endif

namespace libfreenect2
{
namespace usb
{

/**
 * Execute the given event loop.
 * @param cookie Event loop to run.
 */
void EventLoop::static_execute(void *cookie)
{
  static_cast<EventLoop *>(cookie)->execute();
}

EventLoop::EventLoop() :
    shutdown_(false),
    thread_(0),
    usb_context_(0)
{
}

EventLoop::~EventLoop()
{
  stop();
}

/**
 * Start the event-loop thread.
 * @param usb_context Context.
 */
void EventLoop::start(void *usb_context)
{
  if(thread_ == 0)
  {
    shutdown_ = false;
    usb_context_ = usb_context;
    thread_ = new libfreenect2::thread(&EventLoop::static_execute, this);
  }
}

/** Stop the thread. */
void EventLoop::stop()
{
  if(thread_ != 0)
  {
    shutdown_ = true;
    thread_->join();
    delete thread_;
    thread_ = 0;
    usb_context_ = 0;
  }
}

/** Execute the job, until shut down. */
void EventLoop::execute()
{
  this_thread::set_name("USB");
  int last_error = LIBUSB_SUCCESS;
  while(!shutdown_)
  {
    timeval t = {0, 100000};
    const int result = libusb_handle_events_timeout_completed(
        static_cast<libusb_context *>(usb_context_), &t, nullptr);
    if (result == LIBUSB_ERROR_INTERRUPTED)
      continue;
    if (result == LIBUSB_SUCCESS)
    {
      last_error = LIBUSB_SUCCESS;
      continue;
    }
    // Keep pumping events for pending cancellation callbacks, but avoid a
    // tight retry loop or flooding the log when the USB backend fails.
    if (result != last_error)
      LOG_WARNING << "USB event handling failed: " << libusb_error_name(result);
    last_error = result;
    this_thread::sleep_for(chrono::milliseconds(100));
  }
}

} /* namespace usb */
} /* namespace libfreenect2 */
