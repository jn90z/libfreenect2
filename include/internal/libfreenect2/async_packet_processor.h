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

/** @file async_packet_processor.h Asynchronous processing of packets. */

#ifndef ASYNC_PACKET_PROCESSOR_H_
#define ASYNC_PACKET_PROCESSOR_H_

#include <libfreenect2/threading.h>
#include <libfreenect2/packet_processor.h>
#include <libfreenect2/logging.h>
#include <exception>
#include <atomic>
#include <stdexcept>

namespace libfreenect2
{

/**
 * Packet processor that runs asynchronously.
 * @tparam PacketT Type of the packet being processed.
 */
template<typename PacketT>
class AsyncPacketProcessor : public PacketProcessor<PacketT>
{
public:
  typedef PacketProcessor<PacketT>* PacketProcessorPtr;

  /**
   * Constructor.
   * @param processor Object performing the processing.
   */
  AsyncPacketProcessor(PacketProcessorPtr processor) :
    processor_(checkedProcessor(processor)),
    current_packet_available_(false),
    shutdown_(false),
    failed_(false),
    thread_(&AsyncPacketProcessor<PacketT>::static_execute, this)
  {
  }

  virtual ~AsyncPacketProcessor()
  {
    {
      libfreenect2::lock_guard l(packet_mutex_);
      shutdown_ = true;
    }
    packet_condition_.notify_all();

    thread_.join();
  }

  virtual bool ready()
  {
    // The worker owns this mutex while processing. An available lock does
    // not necessarily mean there is no packet queued for the worker yet.
    if (control_pending_.load() || !packet_mutex_.try_lock())
      return false;
    const bool idle = !current_packet_available_ && !shutdown_ && !failed_ && !control_pending_.load();
    packet_mutex_.unlock();
    return idle;
  }

  void waitUntilIdle() override
  {
    libfreenect2::unique_lock l(packet_mutex_);
    packet_condition_.wait(l, [this] { return !current_packet_available_; });
  }

  void withIdleProcessor(const std::function<void()> &action) override
  {
    // Prevent new parser submissions while waiting for the in-flight decode.
    // The device's public control operations are serialized by its caller.
    control_pending_.store(true);
    struct Resume
    {
      std::atomic<bool> &pending;
      ~Resume() { pending.store(false); }
    } resume{control_pending_};
    libfreenect2::unique_lock l(packet_mutex_);
    packet_condition_.wait(l, [this] { return !current_packet_available_; });
    action(); // holds the same mutex as decoding, even if the action throws
  }

  virtual bool good()
  {
    libfreenect2::lock_guard l(packet_mutex_);
    return !failed_ && !shutdown_ && processor_->good();
  }

  virtual void process(const PacketT &packet)
  {
    {
      libfreenect2::unique_lock l(packet_mutex_);
      // Normally the single producer calls ready() first. Even if a packet
      // is already queued, never silently replace its owned buffer.
      packet_condition_.wait(l, [this] { return !current_packet_available_; });
      if (failed_ || shutdown_)
      {
        // process() consumes ownership even when a fault raced with ready().
        PacketT discarded = packet;
        releaseSafely(discarded);
        return;
      }
      current_packet_ = packet;
      current_packet_available_ = true;
    }
    packet_condition_.notify_all();
  }

  virtual void allocateBuffer(PacketT &p, size_t size)
  {
    processor_->allocateBuffer(p, size);
  }

  virtual void releaseBuffer(PacketT &p)
  {
    processor_->releaseBuffer(p);
  }

private:
  PacketProcessorPtr processor_;  ///< The processing routine, executed in the asynchronous thread.
  bool current_packet_available_; ///< Whether #current_packet_ still needs processing.
  PacketT current_packet_{};        ///< Packet being processed.

  bool shutdown_;
  std::atomic<bool> control_pending_{false};
  bool failed_; // protected by packet_mutex_; recreate the pipeline after a fault
  libfreenect2::mutex packet_mutex_; ///< Mutex indicating a new packet can be stored in #current_packet_.
  libfreenect2::condition_variable packet_condition_; ///< Mutex indicating processing is blocked on lack of packets.
  libfreenect2::thread thread_; ///< Asynchronous thread.

  /**
   * Wrapper function to start the thread.
   * @param data The #AsyncPacketProcessor object to use.
   */
  static void static_execute(void *data)
  {
    static_cast<AsyncPacketProcessor<PacketT> *>(data)->execute();
  }

  static PacketProcessorPtr checkedProcessor(PacketProcessorPtr processor)
  {
    if (!processor) throw std::invalid_argument("Null asynchronous processor");
    return processor;
  }

  void reportFailure(const char *message) noexcept
  {
    failed_ = true;
    // A diagnostic must never prevent releasing an owned packet.
    try { LOG_ERROR << "Async decoder stopped: " << message; }
    catch (...) {}
  }

  void releaseSafely(PacketT &packet) noexcept
  {
    try { releaseBuffer(packet); }
    catch (const std::exception &ex) { reportFailure(ex.what()); }
    catch (...) { reportFailure("buffer release failed"); }
  }

  /** Asynchronously process a provided packet. */
  void execute()
  {
    libfreenect2::unique_lock l(packet_mutex_);
    try { this_thread::set_name(processor_->name()); }
    catch (...) { reportFailure("thread naming failed"); }

    for (;;)
    {
      packet_condition_.wait(l, [this] { return shutdown_ || current_packet_available_; });
      if (!current_packet_available_)
        break;

      // Drain a queued packet on shutdown; fail closed on an exception,
      // since a partially completed decoder may no longer be reusable.
      try
      {
        if (!failed_ && processor_->good())
          processor_->process(current_packet_);
      }
      catch (const std::exception &ex) { reportFailure(ex.what()); }
      catch (...) { reportFailure("unknown exception"); }

      releaseSafely(current_packet_);
      current_packet_available_ = false;
      packet_condition_.notify_all();
    }
  }
};

} /* namespace libfreenect2 */
#endif /* ASYNC_PACKET_PROCESSOR_H_ */
