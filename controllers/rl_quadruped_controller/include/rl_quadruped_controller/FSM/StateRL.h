//
// v0.0.3: RL state with decoupled 500 Hz proprioceptive observation, fixed
// 50 Hz sampler/inference and backend-agnostic inference.
// v0.0.4: policy models are owned by RLModelManager; this state consumes the
// active model snapshot, adapts model-order actions/observations to the robot's
// joint order and supports runtime policy switching at inference boundaries.
//

#ifndef STATERL_H
#define STATERL_H

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rl_quadruped_controller/control/CtrlComponent.h>
#include <rl_quadruped_controller/model/PolicyModelConfig.h>
#include <rl_quadruped_controller/model/RLModelManager.h>
#include <rl_quadruped_controller/observation/ObservationHistory.h>
#include <rl_quadruped_controller/observation/ObservationQueue.h>
#include <rl_quadruped_controller/observation/ProprioceptiveObservation.h>

#include "controller_common/FSM/FSMState.h"

struct CtrlComponent;

using rl_quadruped_controller::kProprioceptiveJointCount;
using rl_quadruped_controller::ProprioceptiveFrame;

class StateRL final : public FSMState
{
public:
  StateRL(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component);

  ~StateRL() override;

  void enter() override;

  void run(const rclcpp::Time& time,
           const rclcpp::Duration& period) override;

  void exit() override;

  FSMStateName checkChange() override;

private:
  using Clock = std::chrono::steady_clock;

  struct CommandState
  {
    std::array<double, kProprioceptiveJointCount> position{};
    std::array<double, kProprioceptiveJointCount> velocity{};
    std::array<double, kProprioceptiveJointCount> torque{};
    std::array<double, kProprioceptiveJointCount> kp{};
    std::array<double, kProprioceptiveJointCount> kd{};
  };

  /// Install a new active model snapshot: rebuild history, reset last action and
  /// robot-order default command from the model manifest.
  void configureForModel(const std::shared_ptr<const rl_quadruped_controller::LoadedPolicyModel>& model);
  /// Apply a pending model request (if requested) and detect active-model changes.
  /// Returns true when the active model changed and per-model state was reset.
  bool refreshActiveModel(bool apply_pending);

  void captureProprioceptiveFrame(ProprioceptiveFrame& frame);
  [[nodiscard]] std::vector<float> computeObservation(const ProprioceptiveFrame& frame) const;
  [[nodiscard]] std::vector<float> clampObservation(std::vector<float> observation, double limit) const;
  void inferOnce(const ProprioceptiveFrame& frame);
  void setCommand() const;
  void resetCommandState();

  void startWorkers();
  void stopWorkers();
  void samplerLoop();
  void inferenceLoop();
  void runSynchronousInference();
  void maybeLogStats(Clock::time_point now);

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::shared_ptr<rl_quadruped_controller::RLModelManager> model_manager_;
  std::shared_ptr<const rl_quadruped_controller::LoadedPolicyModel> active_model_;

  double observation_rate_hz_ = rl_quadruped_controller::kDefaultObservationRateHz;
  double inference_rate_hz_ = rl_quadruped_controller::kDefaultInferenceRateHz;
  std::size_t observation_queue_size_ = rl_quadruped_controller::kDefaultObservationQueueSize;
  bool use_rl_thread_ = true;

  // Observation pipeline
  std::unique_ptr<rl_quadruped_controller::ProprioceptiveObservation> observation_;
  std::unique_ptr<rl_quadruped_controller::ObservationQueue<rl_quadruped_controller::ProprioceptiveFrame>>
  inference_queue_;
  std::unique_ptr<rl_quadruped_controller::ObservationHistory> history_;

  // Shared command/action state (controller thread writes commands, inference
  // thread updates them; protected by command_mutex_). last_action_ is in the
  // active model's joint order (same order as the policy's `actions` tensor).
  mutable std::mutex command_mutex_;
  CommandState command_;
  std::array<float, rl_quadruped_controller::kProprioceptiveJointCount> last_action_{};
  std::string backend_name_{"?"};

  // Worker lifecycle
  std::atomic<bool> running_{false};
  std::thread sampler_thread_;
  std::thread inference_thread_;
  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  Clock::time_point next_sync_tick_{};
  Clock::time_point next_observation_tick_{};

  // Diagnostics/rate counters. observation_sequence_ is also used as a frame
  // generation cutoff: frames captured before a model switch are dropped by
  // min_valid_sequence_ (the sampler may still have copied an old frame while
  // the queues were being cleared).
  std::atomic<std::uint64_t> observation_sequence_{0};
  std::atomic<std::uint64_t> min_valid_sequence_{0};
  std::atomic<std::uint64_t> observation_updates_{0};
  std::atomic<std::uint64_t> sampled_frames_{0};
  std::atomic<std::uint64_t> inference_runs_{0};
  Clock::time_point enter_time_{};
  Clock::time_point stats_time_{};
  std::uint64_t last_stats_updates_{0};
  std::uint64_t last_stats_samples_{0};
  std::uint64_t last_stats_inferences_{0};
};

#endif  // STATERL_H
