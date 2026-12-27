//
// RL controller (v0.0.6): three FSM states PASSIVE / FIXEDDOWN / RL.
//
// FIXEDSTAND is no longer an FSM state.  RL is a composite state with two
// internal phases: stand_up (slot `stand`) -> locomotion (slot `rl`, the
// replaceable main motion model).  Stand-up is requested through the StandUp
// ROS action or automatic fall recovery; when the stand-up stability gate
// holds, StateRL switches phase to locomotion without an FSM transition.
//

#ifndef RL_QUADRUPED_CONTROLLER__RL_QUADRUPED_CONTROLLER_H_
#define RL_QUADRUPED_CONTROLLER__RL_QUADRUPED_CONTROLLER_H_

#include <atomic>
#include <chrono>
#include <control_input_msgs/action/stand_up.hpp>
#include <control_input_msgs/msg/inputs.hpp>
#include <controller_interface/controller_interface.hpp>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <unordered_map>
#include <vector>

#include "controller_common/FSM/StateFixedDown.h"
#include "controller_common/FSM/StatePassive.h"
#include "rl_quadruped_controller/FSM/StateRL.h"
#include "rl_quadruped_controller/control/CtrlComponent.h"
#include "rl_quadruped_controller/model/RLModelManager.h"

namespace rl_quadruped_controller {
struct FSMStateList {
    std::shared_ptr<FSMState> invalid;
    std::shared_ptr<FSMState> passive;
    std::shared_ptr<FSMState> fixedDown;
    std::shared_ptr<FSMState> rl;
};

class LeggedGymController final : public controller_interface::ControllerInterface {
   public:
    LeggedGymController() = default;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;

    controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

   private:
    using StandUpAction = control_input_msgs::action::StandUp;
    using StandUpGoalHandle = rclcpp_action::ServerGoalHandle<StandUpAction>;

    enum class StandUpStage {
        NONE,
        WAITING_DOWN,
        DAMPING,
        STAND_UP,
    };

    std::shared_ptr<FSMState> getNextState(FSMStateName stateName) const;
    [[nodiscard]] double projectedGravityZ() const;
    void publishFsmState();
    void publishRlPhase();
    [[nodiscard]] std::string currentRlPhase() const;
    [[nodiscard]] std::string standupStageName() const;

    void zeroStandupControlInputs();
    void beginStandUpInRL();
    void publishStandupFeedback();
    void finishStandupGoal(bool success, const std::string& message, bool canceled = false);
    bool consumeStandupGoalPending();
    bool consumeStandupCancelRequest();

    rclcpp_action::GoalResponse handleStandUpGoal(const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const StandUpAction::Goal> goal);
    rclcpp_action::CancelResponse handleStandUpCancel(const std::shared_ptr<StandUpGoalHandle> goal_handle);
    void handleStandUpAccepted(const std::shared_ptr<StandUpGoalHandle> goal_handle);

    CtrlComponent ctrl_component_;
    CtrlInterfaces ctrl_interfaces_;
    std::vector<std::string> joint_names_;
    std::vector<std::string> command_interface_types_;
    std::vector<std::string> state_interface_types_;

    std::string command_prefix_;

    // IMU Sensor
    std::string imu_name_;
    std::vector<std::string> imu_interface_types_;

    // Per-joint target poses are provided by robot_control.yaml and validated
    // against `joints` (length is config-driven; no fixed 12-DOF default).
    // stand_pos is also the fallback default pose for manifests without
    // default_dof_pos; down_pos is needed only by the legacy FIXEDDOWN PD path.
    std::vector<double> stand_pos_;
    std::vector<double> down_pos_;

    double stand_kp_ = 80.0;
    double stand_kd_ = 3.5;

    // Eager policy loading: robot_control.yaml `policy_models.<slot>` -> model folder.
    // Slots: `rl` = main locomotion model (replaceable; walk_natural now);
    //        `stand` = model-based getup used inside RL's stand_up phase;
    //        `down` = optional model for FIXEDDOWN (legacy PD when absent).
    std::string robot_pkg_ = "go2_description";
    std::map<std::string, rl_quadruped_controller::PolicyModelSlot> policy_model_slots_;
    std::string default_inference_backend_ = "onnx";
    std::string default_inference_model_;

    // Passive-only bringup (e.g. G1 without a policy): skip policy loading and
    // stay in PASSIVE; /control_input commands and the StandUp action are ignored.
    bool passive_only_ = false;

    std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>*> command_interface_map_ = {
        {"effort", &ctrl_interfaces_.joint_torque_command_interface_},
        {"position", &ctrl_interfaces_.joint_position_command_interface_},
        {"velocity", &ctrl_interfaces_.joint_velocity_command_interface_},
        {"kp", &ctrl_interfaces_.joint_kp_command_interface_},
        {"kd", &ctrl_interfaces_.joint_kd_command_interface_}};

    std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>*> state_interface_map_ = {
        {"position", &ctrl_interfaces_.joint_position_state_interface_}, {"effort", &ctrl_interfaces_.joint_effort_state_interface_}, {"velocity", &ctrl_interfaces_.joint_velocity_state_interface_}};

    rclcpp::Subscription<control_input_msgs::msg::Inputs>::SharedPtr control_input_subscription_;

    FSMMode mode_ = FSMMode::NORMAL;
    std::string state_name_;
    FSMStateName next_state_name_ = FSMStateName::INVALID;
    FSMStateList state_list_;
    std::shared_ptr<FSMState> current_state_;
    std::shared_ptr<FSMState> next_state_;
    std::shared_ptr<StateRL> state_rl_;

    // State age (ticks since enter) is used only to wait out FIXEDDOWN's
    // ~1.8 s dwell before the StandUp action starts stand_up.
    std::size_t state_age_ticks_ = 0;
    std::size_t down_dwell_ticks_ = 0;

    // Automatic fall recovery / stand-up damping: a fall detected in RL
    // locomotion (or a StandUp action from RL locomotion) enters PASSIVE for
    // fall_damping_seconds_, then enters RL in the stand_up phase.
    // Fall detection uses projected gravity z (IMU) held continuously;
    // thresholds are configured in robot_control.yaml under `fall_recovery.*`.
    bool fall_recovery_enabled_ = true;
    double fall_gravity_z_threshold_ = -0.5;
    double fall_hold_seconds_ = 0.4;
    double fall_damping_seconds_ = 0.6;
    std::size_t fall_detect_hold_ticks_ = 0;
    std::size_t fall_damping_duration_ticks_ = 0;
    std::size_t fall_detect_ticks_ = 0;
    std::size_t fall_damping_ticks_ = 0;
    bool standup_damping_pending_ = false;

    // StandUp action server: goal -> Stage -> Result; feedback at 10 Hz.
    rclcpp_action::Server<StandUpAction>::SharedPtr standup_action_server_;
    std::mutex standup_mutex_;
    std::shared_ptr<StandUpGoalHandle> standup_goal_;
    bool standup_goal_pending_ = false;  // goal accepted, not yet handled by update()
    bool standup_goal_cancel_ = false;   // cancel requested by the client
    StandUpStage standup_stage_ = StandUpStage::NONE;
    std::chrono::steady_clock::time_point standup_goal_start_{};
    std::chrono::steady_clock::time_point standup_last_feedback_{};
    std::atomic<bool> standup_action_active_{false};

    // State feedback for GUI / rqt: FSM state (passive / fixed down / rl) and,
    // while in RL, the internal phase (stand_up / locomotion).  Published on
    // change + every 100 ticks (5 Hz at 500 Hz), transient_local QoS.
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fsm_state_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr rl_phase_publisher_;
    std::string last_published_rl_phase_;
    std::uint32_t fsm_state_publish_counter_ = 0;
};
}  // namespace rl_quadruped_controller
#endif  // RL_QUADRUPED_CONTROLLER__RL_QUADRUPED_CONTROLLER_H_
