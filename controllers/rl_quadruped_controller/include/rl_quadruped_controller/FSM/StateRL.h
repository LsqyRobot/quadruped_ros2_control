//
// v0.0.3: RL state with decoupled 500 Hz proprioceptive observation, fixed
// 50 Hz sampler/inference and backend-agnostic inference.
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

#include <rl_inference/inference_backend.hpp>
#include <rl_quadruped_controller/control/CtrlComponent.h>
#include <rl_quadruped_controller/observation/ObservationHistory.h>
#include <rl_quadruped_controller/observation/ObservationQueue.h>
#include <rl_quadruped_controller/observation/ProprioceptiveObservation.h>

#include "controller_common/FSM/FSMState.h"

struct CtrlComponent;

using rl_quadruped_controller::kProprioceptiveJointCount;
using rl_quadruped_controller::ProprioceptiveFrame;

/** Model metadata loaded from <model_folder>/config.yaml. */
struct ModelParams
{
  std::string model_name;
  std::string framework = "isaacgym";
  int decimation = 1;  // legacy model metadata; timing uses observation/inference_rate_hz
  int num_observations = 0;
  std::vector<std::string> observations;
  std::vector<int> observations_history;
  double action_scale = 1.0;
  double hip_scale_reduction = 1.0;
  std::vector<int> hip_scale_reduction_indices;
  int num_of_dofs = 12;
  double lin_vel_scale = 1.0;
  double ang_vel_scale = 1.0;
  double dof_pos_scale = 1.0;
  double dof_vel_scale = 1.0;
  double clip_obs = 100.0;
  std::vector<float> clip_actions_upper;
  std::vector<float> clip_actions_lower;
  std::vector<float> torque_limits;
  std::vector<float> rl_kd;
  std::vector<float> rl_kp;
  std::vector<float> commands_scale;
  std::vector<float> default_dof_pos;
};

class StateRL final : public FSMState
{
public:
  explicit StateRL(CtrlInterfaces& ctrl_interfaces,
                   CtrlComponent& ctrl_component,
                   const std::vector<double>& target_pos);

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

  void loadYaml(const std::string& config_path);
  void captureProprioceptiveFrame(ProprioceptiveFrame& frame);
  [[nodiscard]] std::vector<float> computeObservation(const ProprioceptiveFrame& frame,
                                                      const std::array<float, kProprioceptiveJointCount>& last_action) const;
  [[nodiscard]] std::vector<float> clampObservation(std::vector<float> observation) const;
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
  std::string robot_pkg_ = "go2_description";
  std::string model_folder_ = "himloco";
  std::string inference_backend_name_ = "torch";
  std::string inference_model_ = "";

  bool enable_estimator_;
  std::shared_ptr<Estimator>& estimator_;

  // Parameters
  ModelParams params_;
  std::vector<float> init_pos_;
  double observation_rate_hz_ = rl_quadruped_controller::kDefaultObservationRateHz;
  double inference_rate_hz_ = rl_quadruped_controller::kDefaultInferenceRateHz;
  std::size_t observation_queue_size_ = rl_quadruped_controller::kDefaultObservationQueueSize;
  bool use_rl_thread_ = true;

  // Observation pipeline
  std::unique_ptr<rl_quadruped_controller::ProprioceptiveObservation> observation_;
  std::unique_ptr<rl_quadruped_controller::ObservationQueue<rl_quadruped_controller::ProprioceptiveFrame>>
  inference_queue_;
  std::unique_ptr<rl_quadruped_controller::ObservationHistory> history_;
  std::unique_ptr<rl_inference::InferenceBackend> backend_;

  // Shared command/action state (controller thread writes commands, inference
  // thread updates them; protected by command_mutex_).
  mutable std::mutex command_mutex_;
  CommandState command_;
  std::array<float, rl_quadruped_controller::kProprioceptiveJointCount> last_action_{};

  // Worker lifecycle
  std::atomic<bool> running_{false};
  std::thread sampler_thread_;
  std::thread inference_thread_;
  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  Clock::time_point next_sync_tick_{};
  Clock::time_point next_observation_tick_{};

  // Diagnostics/rate counters
  std::uint64_t observation_sequence_{0};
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
