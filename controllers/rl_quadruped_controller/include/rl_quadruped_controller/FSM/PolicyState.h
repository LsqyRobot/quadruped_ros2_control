//
// Model-driven policy runner used by the RL state.
//
// v0.0.3: 500 Hz proprioceptive observation queue and backend-agnostic 50 Hz
// inference worker. v0.0.10: the 50 Hz sampler is driven by the controller
// update timestamp (simulation time when use_sim_time=true, wall time otherwise)
// instead of a wall-clock thread; only the inference worker remains a thread.
// v0.0.4: each runner binds one `policy_models.<slot>` model at construction
// (loaded eagerly at controller startup). v0.0.6: the RL controller no longer
// has a FIXEDSTAND FSM state.
// StateRL owns two runners as internal phases: `stand_up` (slot `stand`,
// PolicyTransition::STAND_UP) and `locomotion` (slot `rl`, PolicyTransition::RL).
// FIXEDDOWN can still be model-driven through the optional `down` slot.
//

#ifndef POLICYSTATE_H
#define POLICYSTATE_H

#include <rl_quadruped_controller/FSM/PolicyTransition.h>
#include <rl_quadruped_controller/control/CtrlComponent.h>
#include <rl_quadruped_controller/model/PolicyModelConfig.h>
#include <rl_quadruped_controller/model/RLModelManager.h>
#include <rl_quadruped_controller/observation/ObservationHistory.h>
#include <rl_quadruped_controller/observation/ObservationQueue.h>
#include <rl_quadruped_controller/observation/ProprioceptiveObservation.h>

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

#include "controller_common/FSM/FSMState.h"

struct CtrlComponent;

using rl_quadruped_controller::ProprioceptiveFrame;

class PolicyState : public FSMState {
   public:
    PolicyState(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component, FSMStateName state_name, std::string state_name_string, std::string policy_slot,
                rl_quadruped_controller::PolicyTransition transition);

    ~PolicyState() override;

    void enter() override;

    void run(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    void exit() override;

    FSMStateName checkChange() override;

    // Stand-up phase completion gate (used by StateRL, not by an FSM transition).
    struct StandGateStatus {
        bool enabled{false};      // stand_up phase + auto_stand_to_rl model config
        bool satisfied{false};    // gate has held for stand_complete_hold_seconds
        float gravity_z{-1.0f};   // last projected gravity z (upright ~= -1)
        float joint_error{0.0f};  // last mean |q - stand default pose| [rad]
    };
    [[nodiscard]] StandGateStatus standGateStatus() const;

   protected:
    struct CommandState {
        std::vector<double> position;
        std::vector<double> velocity;
        std::vector<double> torque;
        std::vector<double> kp;
        std::vector<double> kd;

        void resize(std::size_t n) {
            position.assign(n, 0.0);
            velocity.assign(n, 0.0);
            torque.assign(n, 0.0);
            kp.assign(n, 0.0);
            kd.assign(n, 0.0);
        }
    };

    void configureForModel(const std::shared_ptr<const rl_quadruped_controller::LoadedPolicyModel>& model);

    void captureProprioceptiveFrame(ProprioceptiveFrame& frame, const rclcpp::Time& now);
    [[nodiscard]] std::vector<float> computeObservation(const ProprioceptiveFrame& frame) const;
    [[nodiscard]] std::vector<float> clampObservation(std::vector<float> observation, double limit) const;
    void inferOnce(const ProprioceptiveFrame& frame);
    void setCommand() const;
    void resetCommandState();

    void startWorkers();
    void stopWorkers();
    void inferenceLoop();
    void maybeLogStats(const rclcpp::Time& now);

    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
    std::shared_ptr<const rl_quadruped_controller::LoadedPolicyModel> active_model_;
    std::string policy_slot_;
    rl_quadruped_controller::PolicyTransition transition_;
    std::size_t min_dwell_ticks_{0};
    std::size_t dwell_ticks_{0};

    double observation_rate_hz_ = rl_quadruped_controller::kDefaultObservationRateHz;
    double inference_rate_hz_ = rl_quadruped_controller::kDefaultInferenceRateHz;
    std::size_t observation_queue_size_ = rl_quadruped_controller::kDefaultObservationQueueSize;
    bool use_rl_thread_ = true;

    // Observation pipeline
    std::unique_ptr<rl_quadruped_controller::ProprioceptiveObservation> observation_;
    std::unique_ptr<rl_quadruped_controller::ObservationQueue<rl_quadruped_controller::ProprioceptiveFrame>> inference_queue_;
    std::unique_ptr<rl_quadruped_controller::ObservationHistory> history_;
    // Reused capture buffer; joint vectors are sized from num_dofs_ in configure.
    rl_quadruped_controller::ProprioceptiveFrame capture_frame_;

    // Shared command/action state (controller thread writes commands, inference
    // thread updates them; protected by command_mutex_). last_action_ is in the
    // active model's joint order (same order as the policy's `actions` tensor).
    mutable std::mutex command_mutex_;
    std::size_t num_dofs_{0};
    CommandState command_;
    std::vector<float> last_action_;

    // Optional first-order action-target EMA (0 < alpha < 1; getup uses 0.6).
    // The filter is re-initialized from the current joint positions on state entry,
    // matching IsaacLab SmoothJointPositionAction's per-episode reset behavior.
    bool action_ema_initialized_{false};
    std::vector<float> action_ema_position_robot_;

    // Stand-up completion detector (STAND_UP phase; only when the model config
    // enables auto_stand_to_rl): continuous ticks with projected gravity z and
    // joint-pose error inside the configured gate.
    std::size_t upright_ticks_{0};
    float last_stand_gravity_z_{-1.0f};
    float last_stand_joint_error_{0.0f};

    // Worker lifecycle. Sampling is scheduled from the controller update
    // timestamp (500 Hz in both stacks); only inference runs on a worker thread.
    // With ROS use_sim_time=true this is Webots simulation time; with
    // use_sim_time=false it is wall time. No wall-clock sleeps drive the policy.
    std::atomic<bool> running_{false};
    std::thread inference_thread_;
    std::mutex worker_mutex_;
    std::condition_variable worker_cv_;
    bool schedule_initialized_{false};
    rclcpp::Time next_observation_time_{};
    rclcpp::Time next_sample_time_{};

    // Diagnostics/rate counters
    std::uint64_t observation_sequence_{0};
    std::atomic<std::uint64_t> observation_updates_{0};
    std::atomic<std::uint64_t> sampled_frames_{0};
    std::atomic<std::uint64_t> inference_runs_{0};
    rclcpp::Time stats_time_{};
    std::uint64_t last_stats_updates_{0};
    std::uint64_t last_stats_samples_{0};
    std::uint64_t last_stats_inferences_{0};
};

#endif  // POLICYSTATE_H
