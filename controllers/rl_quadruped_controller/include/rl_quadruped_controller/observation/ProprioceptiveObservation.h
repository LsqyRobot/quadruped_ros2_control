//
// v0.0.3: proprioceptive observation abstraction for the RL pipeline.
//
// The controller's 500 Hz loop calls update() with a timestamped
// ProprioceptiveFrame. Frames go into a bounded queue (default 100 frames).
// PolicyState samples it at 50 Hz from the controller update timestamp (sim or
// wall time; v0.0.10) and pushes the latest frame into the inference queue.
// Future observation sources (vision/depth at 10-50 Hz) follow the
// ObservationSource contract and can use their own ObservationQueue<T> without
// changing the 50 Hz inference cadence.
//

#ifndef RL_QUADRUPED_CONTROLLER_PROPRIOCEPTIVE_OBSERVATION_H
#define RL_QUADRUPED_CONTROLLER_PROPRIOCEPTIVE_OBSERVATION_H

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "rl_quadruped_controller/observation/ObservationQueue.h"
#include "rl_quadruped_controller/observation/ObservationSource.h"

namespace rl_quadruped_controller {
inline constexpr double kDefaultObservationRateHz = 500.0;
inline constexpr double kDefaultInferenceRateHz = 50.0;
inline constexpr std::size_t kDefaultObservationQueueSize = 100;

/**
 * One raw proprioceptive sample captured at the observation update rate
 * (default 500 Hz). Angles in rad, angular rates in rad/s, linear acceleration
 * in m/s^2; quaternion is [w, x, y, z]. The legacy Kalman Estimator (and its
 * base linear velocity output) was removed in v0.0.4; models requiring a
 * `lin_vel` observation are rejected by PolicyModelConfig.
 */
struct ProprioceptiveFrame {
    std::uint64_t sequence{0};
    /** Controller timestamp in seconds (ROS clock: sim time or wall time). */
    double stamp_sec{0.0};
    std::array<float, 4> quaternion_wxyz{{1.0f, 0.0f, 0.0f, 0.0f}};
    std::array<float, 3> gyroscope_xyz{{0.0f, 0.0f, 0.0f}};
    std::array<float, 3> accelerometer_xyz{{0.0f, 0.0f, 0.0f}};
    /** Per-joint vectors are sized from the controller's `joints` config
     *  (the active model's num_of_dofs), not from a fixed 12-DOF layout. */
    std::vector<float> joint_position;
    std::vector<float> joint_velocity;
    /** Command input in policy convention: x forward, y left, yaw rate. */
    std::array<float, 3> commands_xyz{{0.0f, 0.0f, 0.0f}};
    /** Last action after clipping + hip scale reduction, before action_scale;
     *  expressed in the active policy's joint_order (model order). */
    std::vector<float> last_action;
};

class ProprioceptiveObservation final : public ObservationSource {
   public:
    explicit ProprioceptiveObservation(double rate_hz = kDefaultObservationRateHz, std::size_t queue_size = kDefaultObservationQueueSize);

    std::string name() const override { return "proprioception"; }
    double rateHz() const override { return rate_hz_; }
    std::size_t queueCapacity() const override { return queue_.capacity(); }
    unsigned long long updateCount() const override { return queue_.pushed(); }
    unsigned long long droppedCount() const override { return queue_.dropped(); }

    /** Called from the 500 Hz controller update loop. Thread-safe. */
    void update(const ProprioceptiveFrame& frame);

    /** Copy the newest frame under the queue lock. */
    bool latest(ProprioceptiveFrame& out) const;

    /** Copy all retained frames, oldest first. Useful for diagnostics/batching. */
    std::vector<ProprioceptiveFrame> snapshot() const;

    std::size_t size() const;
    void reset();

   private:
    const double rate_hz_;
    ObservationQueue<ProprioceptiveFrame> queue_;
};

}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER_PROPRIOCEPTIVE_OBSERVATION_H
