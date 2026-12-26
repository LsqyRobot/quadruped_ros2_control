//
// v0.0.3: observation-source interface.
//
// Proprioception is the first concrete source. A future vision source (e.g.
// depth images at 10-50 Hz) can implement the same metadata interface and use
// ObservationQueue<T> with its own frame type; inference stays a fixed 50 Hz
// consumer regardless of source rates.
//

#ifndef RL_QUADRUPED_CONTROLLER_OBSERVATION_SOURCE_H
#define RL_QUADRUPED_CONTROLLER_OBSERVATION_SOURCE_H

#include <cstddef>
#include <string>

namespace rl_quadruped_controller
{
class ObservationSource
{
public:
  virtual ~ObservationSource() = default;

  /** Stable source name (e.g. "proprioception"). */
  virtual std::string name() const = 0;

  /** Nominal update rate of this observation source in Hz. */
  virtual double rateHz() const = 0;

  /** Maximum number of frames retained by this source's queue. */
  virtual std::size_t queueCapacity() const = 0;

  /** Total updates accepted since the last reset. */
  virtual unsigned long long updateCount() const = 0;

  /** Total frames dropped because the queue was full since the last reset. */
  virtual unsigned long long droppedCount() const = 0;
};

}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER_OBSERVATION_SOURCE_H
