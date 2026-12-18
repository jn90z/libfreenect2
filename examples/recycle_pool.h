#pragma once
// Recycle large worker-owned buffers only when the last consumer releases
// its shared_ptr. The mutex creates a handoff between UI and worker threads.
#include <array>
#include <cstddef>
#include <memory>
#include <mutex>
#include <utility>

namespace kinect_viewer
{
template<class T, size_t Retained = 3>
class RecyclePool
{
  struct State
  {
    std::mutex mutex;
    std::array<std::unique_ptr<T>, Retained> idle;
  };
  std::shared_ptr<State> state_ = std::make_shared<State>();
public:
  RecyclePool() = default;
  RecyclePool(const RecyclePool &) = delete;
  RecyclePool &operator=(const RecyclePool &) = delete;

  std::shared_ptr<T> acquire()
  {
    std::unique_ptr<T> object;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      for (auto &slot : state_->idle)
        if (slot) { object = std::move(slot); break; }
    }
    if (!object) object = std::make_unique<T>();
    // Weak ownership lets the pool and free buffers disappear at end of
    // capture even if the UI still holds the last displayed/frozen frame.
    return std::shared_ptr<T>(object.release(), [owner = std::weak_ptr<State>(state_)](T *raw) noexcept {
      std::unique_ptr<T> returned(raw);
      if (auto state = owner.lock())
      {
        std::lock_guard<std::mutex> lock(state->mutex);
        for (auto &slot : state->idle)
          if (!slot) { slot = std::move(returned); return; }
      }
      // Pool full or destroyed: unique_ptr frees the object here.
    });
  }
};
}
