#pragma once
// Hardware-independent stream health and reconnect policy. Counters describe
// frames observed by the consumer, not physical USB packet loss.
#include <array>
#include <cstdint>

namespace kinect_viewer
{
struct SequenceHealth
{
  uint64_t observed = 0;
  uint64_t missing = 0;
  uint64_t duplicates = 0;
  uint64_t discontinuities = 0;
  uint32_t last = 0;

  void observe(uint32_t sequence)
  {
    if (observed++)
    {
      // Unsigned subtraction handles 32-bit counter wrap. Treat backwards or
      // excessively large jumps as a reset rather than billions of losses.
      const uint32_t delta = sequence - last;
      if (delta == 0) ++duplicates;
      else if (delta <= 10000) missing += delta - 1;
      else ++discontinuities;
    }
    last = sequence;
  }
};

enum class CaptureResult { done, timed_out, retryable_error, fatal_error };

// Only a timeout after a successful device start initiates recovery. Opening
// failures during recovery may retry; startup mistakes never cause a loop.
class ReconnectBudget
{
public:
  static constexpr unsigned maximum_attempts = 10;
  explicit ReconnectBudget(bool enabled) : enabled_(enabled) {}
  bool next(CaptureResult result, bool stopped)
  {
    if (!enabled_ || stopped || attempts_ >= maximum_attempts ||
        (result != CaptureResult::timed_out &&
         !(attempts_ && result == CaptureResult::retryable_error)))
      return false;
    ++attempts_;
    return true;
  }
  unsigned attempts() const { return attempts_; }
private:
  bool enabled_;
  unsigned attempts_ = 0;
};
}
