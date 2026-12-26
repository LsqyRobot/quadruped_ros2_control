//
// v0.0.3: thread-safe proprioceptive observation queue implementation.
//

#include "rl_quadruped_controller/observation/ProprioceptiveObservation.h"

#include <utility>

namespace rl_quadruped_controller
{
ProprioceptiveObservation::ProprioceptiveObservation(
  const double rate_hz, const std::size_t queue_size)
  : rate_hz_(rate_hz > 0.0 ? rate_hz : kDefaultObservationRateHz),
    queue_(queue_size)
{
}

void ProprioceptiveObservation::update(const ProprioceptiveFrame& frame)
{
  queue_.push(frame);
}

bool ProprioceptiveObservation::latest(ProprioceptiveFrame& out) const
{
  return queue_.latest(out);
}

std::vector<ProprioceptiveFrame> ProprioceptiveObservation::snapshot() const
{
  return queue_.snapshot();
}

std::size_t ProprioceptiveObservation::size() const
{
  return queue_.size();
}

void ProprioceptiveObservation::reset()
{
  queue_.clear();
}

}  // namespace rl_quadruped_controller
