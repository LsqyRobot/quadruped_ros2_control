//
// v0.0.3: thread-safe bounded queue used by the RL observation/inference pipeline.
//

#ifndef RL_QUADRUPED_CONTROLLER_OBSERVATION_QUEUE_H
#define RL_QUADRUPED_CONTROLLER_OBSERVATION_QUEUE_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <utility>
#include <vector>

namespace rl_quadruped_controller
{
/**
 * A small mutex-protected FIFO ring buffer with fixed capacity.
 *
 * The queue is intentionally generic so future observation types (e.g. a
 * low-rate depth-image stream) can reuse the exact same bounded-buffer
 * semantics. When full, push() drops the oldest item and increments dropped().
 * All accessors are safe to call from the controller, sampler and inference
 * threads; a single mutex protects the deque and counters.
 */
template <typename T>
class ObservationQueue
{
public:
  explicit ObservationQueue(std::size_t capacity = 100)
    : capacity_(capacity == 0 ? std::size_t{1} : capacity)
  {
  }

  ObservationQueue(const ObservationQueue&) = delete;
  ObservationQueue& operator=(const ObservationQueue&) = delete;

  void push(T value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.size() >= capacity_)
    {
      queue_.pop_front();
      ++dropped_;
    }
    queue_.push_back(std::move(value));
    ++pushed_;
  }

  /** Copy the newest item without removing it. */
  bool latest(T& out) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty())
    {
      return false;
    }
    out = queue_.back();
    return true;
  }

  /** Move the newest item out and discard older queued items (latest-wins consumer). */
  bool popLatest(T& out)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty())
    {
      return false;
    }
    out = std::move(queue_.back());
    queue_.clear();
    return true;
  }

  std::vector<T> snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::vector<T>(queue_.begin(), queue_.end());
  }

  bool empty() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.empty();
  }

  std::size_t size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

  std::size_t capacity() const
  {
    return capacity_;
  }

  std::uint64_t pushed() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return pushed_;
  }

  std::uint64_t dropped() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.clear();
    pushed_ = 0;
    dropped_ = 0;
  }

private:
  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::deque<T> queue_;
  std::uint64_t pushed_{0};
  std::uint64_t dropped_{0};
};

}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER_OBSERVATION_QUEUE_H
