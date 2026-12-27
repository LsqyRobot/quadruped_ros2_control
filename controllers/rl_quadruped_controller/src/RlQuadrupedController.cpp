//
// Created by tlab-uav on 24-10-4.
//

#include "rl_quadruped_controller/RlQuadrupedController.h"

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <set>
#include <sstream>
#include <utility>

namespace rl_quadruped_controller {
using config_type = controller_interface::interface_configuration_type;

controller_interface::InterfaceConfiguration LeggedGymController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

    conf.names.reserve(joint_names_.size() * command_interface_types_.size());
    for (const auto& joint_name : joint_names_) {
        for (const auto& interface_type : command_interface_types_) {
            if (!command_prefix_.empty()) {
                conf.names.push_back(command_prefix_ + "/" + joint_name + "/" += interface_type);
            } else {
                conf.names.push_back(joint_name + "/" += interface_type);
            }
        }
    }

    return conf;
}

controller_interface::InterfaceConfiguration LeggedGymController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

    conf.names.reserve(joint_names_.size() * state_interface_types_.size());
    for (const auto& joint_name : joint_names_) {
        for (const auto& interface_type : state_interface_types_) {
            conf.names.push_back(joint_name + "/" += interface_type);
        }
    }

    for (const auto& interface_type : imu_interface_types_) {
        conf.names.push_back(imu_name_ + "/" += interface_type);
    }

    return conf;
}

void LeggedGymController::publishFsmState() {
    if (!fsm_state_publisher_ || !current_state_) {
        return;
    }
    std_msgs::msg::String message;
    message.data = current_state_->state_name_string;
    fsm_state_publisher_->publish(message);
}

std::string LeggedGymController::currentRlPhase() const {
    if (!current_state_ || current_state_->state_name != FSMStateName::RL || !state_rl_) {
        return "";
    }
    return state_rl_->phaseName();
}

void LeggedGymController::publishRlPhase() {
    if (!rl_phase_publisher_ || !current_state_) {
        return;
    }
    std_msgs::msg::String message;
    message.data = currentRlPhase();
    rl_phase_publisher_->publish(message);
    last_published_rl_phase_ = message.data;
}

double LeggedGymController::projectedGravityZ() const {
    const auto& imu = ctrl_interfaces_.imu_state_interface_;
    if (imu.size() < 4) {
        return -1.0;  // unknown orientation: treat as upright, do not trigger a fall
    }
    // Same inverse-rotation of (0,0,-1) as the observation builder.
    const double w = imu[0].get().get_value();
    const double x = imu[1].get().get_value();
    const double y = imu[2].get().get_value();
    const double z = imu[3].get().get_value();
    (void)x;
    (void)y;
    return 1.0 - 2.0 * (w * w + z * z);
}

std::string LeggedGymController::standupStageName() const {
    switch (standup_stage_) {
        case StandUpStage::WAITING_DOWN:
            return "waiting_down";
        case StandUpStage::DAMPING:
            return "damping";
        case StandUpStage::STAND_UP:
            return "stand_up";
        default:
            return "pending";
    }
}

void LeggedGymController::zeroStandupControlInputs() {
    ctrl_interfaces_.control_inputs_.command = 0;
    ctrl_interfaces_.control_inputs_.lx = 0.0;
    ctrl_interfaces_.control_inputs_.ly = 0.0;
    ctrl_interfaces_.control_inputs_.rx = 0.0;
    ctrl_interfaces_.control_inputs_.ry = 0.0;
}

void LeggedGymController::beginStandUpInRL() {
    zeroStandupControlInputs();
    state_rl_->requestStandUpOnEnter();
    next_state_name_ = FSMStateName::RL;
    standup_damping_pending_ = false;
    fall_damping_ticks_ = 0;
    fall_detect_ticks_ = 0;
}

bool LeggedGymController::consumeStandupGoalPending() {
    std::lock_guard<std::mutex> lock(standup_mutex_);
    const bool pending = standup_goal_pending_;
    standup_goal_pending_ = false;
    return pending;
}

bool LeggedGymController::consumeStandupCancelRequest() {
    std::lock_guard<std::mutex> lock(standup_mutex_);
    const bool cancel = standup_goal_cancel_;
    standup_goal_cancel_ = false;
    return cancel;
}

void LeggedGymController::publishStandupFeedback() {
    std::shared_ptr<StandUpGoalHandle> goal;
    {
        std::lock_guard<std::mutex> lock(standup_mutex_);
        goal = standup_goal_;
    }
    if (!goal) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    auto feedback = std::make_shared<StandUpAction::Feedback>();
    feedback->phase = standupStageName();
    feedback->fsm_state = current_state_ ? current_state_->state_name_string : "unknown";
    feedback->elapsed_sec = std::chrono::duration<double>(now - standup_goal_start_).count();
    if (current_state_ && current_state_->state_name == FSMStateName::RL && state_rl_) {
        const auto gate = state_rl_->standGateStatus();
        feedback->projected_gravity_z = gate.gravity_z;
        feedback->joint_error = gate.joint_error;
    } else {
        feedback->projected_gravity_z = static_cast<float>(projectedGravityZ());
        feedback->joint_error = 0.0f;
    }
    goal->publish_feedback(feedback);
}

void LeggedGymController::finishStandupGoal(const bool success, const std::string& message, const bool canceled) {
    std::shared_ptr<StandUpGoalHandle> goal;
    {
        std::lock_guard<std::mutex> lock(standup_mutex_);
        goal = standup_goal_;
        standup_goal_.reset();
        standup_goal_pending_ = false;
        standup_goal_cancel_ = false;
    }
    standup_stage_ = StandUpStage::NONE;
    if (!goal) {
        return;
    }
    auto result = std::make_shared<StandUpAction::Result>();
    result->success = success;
    result->message = message;
    if (canceled) {
        goal->canceled(result);
        RCLCPP_INFO(get_node()->get_logger(), "StandUp action canceled: %s", message.c_str());
    } else if (success) {
        goal->succeed(result);
        RCLCPP_INFO(get_node()->get_logger(), "StandUp action succeeded: %s", message.c_str());
    } else {
        goal->abort(result);
        RCLCPP_WARN(get_node()->get_logger(), "StandUp action aborted: %s", message.c_str());
    }
}

rclcpp_action::GoalResponse LeggedGymController::handleStandUpGoal(const rclcpp_action::GoalUUID& /*uuid*/, std::shared_ptr<const StandUpAction::Goal> /*goal*/) {
    std::lock_guard<std::mutex> lock(standup_mutex_);
    if (!standup_action_active_.load() || standup_goal_) {
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse LeggedGymController::handleStandUpCancel(const std::shared_ptr<StandUpGoalHandle> /*goal_handle*/) {
    std::lock_guard<std::mutex> lock(standup_mutex_);
    standup_goal_cancel_ = true;
    return rclcpp_action::CancelResponse::ACCEPT;
}

void LeggedGymController::handleStandUpAccepted(const std::shared_ptr<StandUpGoalHandle> goal_handle) {
    std::lock_guard<std::mutex> lock(standup_mutex_);
    standup_goal_ = goal_handle;
    standup_goal_pending_ = true;
    standup_goal_cancel_ = false;
}

controller_interface::return_type LeggedGymController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
    if (passive_only_) {
        // No policy is loaded: stay in PASSIVE and ignore command input.
        // StatePassive::enter() has already set kp=0/kd=1; no transition is allowed.
        ctrl_interfaces_.control_inputs_.command = 0;
        current_state_->run(time, period);
        if (++fsm_state_publish_counter_ >= 100) {
            fsm_state_publish_counter_ = 0;
            publishFsmState();
        }
        return controller_interface::return_type::OK;
    }

    if (mode_ == FSMMode::NORMAL) {
        ++state_age_ticks_;
        current_state_->run(time, period);
        next_state_name_ = current_state_->checkChange();

        std::shared_ptr<StandUpGoalHandle> action_goal;
        {
            std::lock_guard<std::mutex> lock(standup_mutex_);
            action_goal = standup_goal_;
        }
        bool action_goal_active = static_cast<bool>(action_goal);
        const bool new_action_goal = consumeStandupGoalPending();
        const bool cancel_action_goal = consumeStandupCancelRequest();

        // ---- StandUp action: cancel ---------------------------------------
        if (action_goal_active && cancel_action_goal) {
            RCLCPP_INFO(get_node()->get_logger(), "StandUp action canceled by client; returning to PASSIVE damping");
            finishStandupGoal(false, "stand-up canceled by client", true);
            action_goal_active = false;
            standup_damping_pending_ = false;
            fall_damping_ticks_ = 0;
            zeroStandupControlInputs();
            next_state_name_ = FSMStateName::PASSIVE;
        }

        // ---- StandUp action: new goal -------------------------------------
        if (action_goal_active && new_action_goal) {
            const auto now = std::chrono::steady_clock::now();
            standup_goal_start_ = now;
            standup_last_feedback_ = now - std::chrono::milliseconds(200);
            standup_stage_ = StandUpStage::NONE;
            RCLCPP_INFO(get_node()->get_logger(), "StandUp action accepted (current fsm_state='%s')", current_state_->state_name_string.c_str());
            if (!state_rl_ || !state_rl_->hasStandUpModel()) {
                RCLCPP_WARN(get_node()->get_logger(), "StandUp action rejected: no 'stand' policy model configured");
                finishStandupGoal(false, "no 'stand' policy model configured");
                action_goal_active = false;
            } else if (current_state_->state_name == FSMStateName::FIXEDDOWN) {
                standup_stage_ = StandUpStage::WAITING_DOWN;
                RCLCPP_INFO(get_node()->get_logger(), "StandUp action: waiting for FIXEDDOWN dwell before calling stand_up");
            } else if (current_state_->state_name == FSMStateName::PASSIVE) {
                if (standup_damping_pending_) {
                    standup_stage_ = StandUpStage::DAMPING;
                    RCLCPP_INFO(get_node()->get_logger(), "StandUp action: joining the ongoing PASSIVE damping countdown");
                } else {
                    // PASSIVE is also the startup state (the robot may still be
                    // standing).  Do not run the getup policy on an upright
                    // robot: first go through the PD FIXEDDOWN pose, wait its
                    // 1.8 s dwell, then call stand_up.  Fall recovery has its
                    // own pending-damping branch above (goes straight to RL
                    // stand_up after fall_recovery.damping_seconds).
                    zeroStandupControlInputs();
                    next_state_name_ = FSMStateName::FIXEDDOWN;
                    standup_stage_ = StandUpStage::WAITING_DOWN;
                    RCLCPP_INFO(get_node()->get_logger(),
                                "StandUp action: PASSIVE -> FIXEDDOWN first (safe down pose), "
                                "then stand_up after the 1.8 s dwell");
                }
            } else if (current_state_->state_name == FSMStateName::RL) {
                if (state_rl_->phaseIsStandUp()) {
                    RCLCPP_WARN(get_node()->get_logger(), "StandUp action rejected: stand_up already in progress");
                    finishStandupGoal(false, "stand_up is already in progress");
                    action_goal_active = false;
                } else {
                    zeroStandupControlInputs();
                    standup_damping_pending_ = true;
                    fall_damping_ticks_ = 0;
                    standup_stage_ = StandUpStage::DAMPING;
                    next_state_name_ = FSMStateName::PASSIVE;
                    RCLCPP_INFO(get_node()->get_logger(), "StandUp action: RL locomotion -> PASSIVE damping (%.2f s) before stand_up", fall_damping_seconds_);
                }
            } else {
                finishStandupGoal(false, "unsupported FSM state for stand-up");
                action_goal_active = false;
            }
        }

        // ---- Explicit operator commands win over a running action ---------
        if (action_goal_active) {
            const int command = ctrl_interfaces_.control_inputs_.command;
            const bool operator_overrode = command == 1 || (command == 2 && (current_state_->state_name == FSMStateName::RL || current_state_->state_name == FSMStateName::PASSIVE));
            if (operator_overrode) {
                RCLCPP_INFO(get_node()->get_logger(), "StandUp action aborted by operator command=%d", command);
                finishStandupGoal(false, "stand-up aborted by operator command");
                action_goal_active = false;
                standup_damping_pending_ = false;
                fall_damping_ticks_ = 0;
                next_state_name_ = command == 1 ? FSMStateName::PASSIVE : FSMStateName::FIXEDDOWN;
            }
        }

        // ---- StandUp action: FIXEDDOWN waits out its dwell ----------------
        if (action_goal_active && standup_stage_ == StandUpStage::WAITING_DOWN) {
            if (current_state_->state_name == FSMStateName::FIXEDDOWN) {
                if (state_age_ticks_ >= down_dwell_ticks_) {
                    beginStandUpInRL();
                    standup_stage_ = StandUpStage::STAND_UP;
                    RCLCPP_INFO(get_node()->get_logger(), "StandUp action: FIXEDDOWN dwell complete -> start stand_up in RL phase");
                }
            } else if (current_state_->state_name == FSMStateName::PASSIVE) {
                if (standup_damping_pending_) {
                    standup_stage_ = StandUpStage::DAMPING;
                } else {
                    zeroStandupControlInputs();
                    next_state_name_ = FSMStateName::FIXEDDOWN;
                }
            } else if (current_state_->state_name == FSMStateName::RL) {
                if (state_rl_->phaseIsStandUp()) {
                    standup_stage_ = StandUpStage::STAND_UP;
                } else {
                    zeroStandupControlInputs();
                    standup_damping_pending_ = true;
                    fall_damping_ticks_ = 0;
                    standup_stage_ = StandUpStage::DAMPING;
                    next_state_name_ = FSMStateName::PASSIVE;
                }
            } else {
                finishStandupGoal(false, "FSM state changed while waiting for FIXEDDOWN");
                action_goal_active = false;
            }
        }

        // ---- Automatic fall detection: RL locomotion only, no action goal ---
        const bool can_detect_fall = fall_recovery_enabled_ && state_rl_ && state_rl_->hasStandUpModel() && !action_goal_active && !standup_damping_pending_ &&
                                     current_state_->state_name == FSMStateName::RL && state_rl_->phaseIsLocomotion();
        if (can_detect_fall) {
            const int command = ctrl_interfaces_.control_inputs_.command;
            if (command != 1 && command != 2) {
                // Sustained non-upright orientation in RL locomotion => fall.
                // Brief tilts in jumps do not trigger (condition must hold).
                if (projectedGravityZ() > fall_gravity_z_threshold_) {
                    ++fall_detect_ticks_;
                    if (fall_detect_ticks_ >= fall_detect_hold_ticks_) {
                        RCLCPP_WARN(get_node()->get_logger(),
                                    "Fall detected in RL locomotion (projected_gravity_z=%.3f > %.3f for >= %.2f s): "
                                    "entering PASSIVE damping before stand_up",
                                    projectedGravityZ(), fall_gravity_z_threshold_, fall_hold_seconds_);
                        zeroStandupControlInputs();
                        standup_damping_pending_ = true;
                        fall_damping_ticks_ = 0;
                        fall_detect_ticks_ = 0;
                        next_state_name_ = FSMStateName::PASSIVE;
                    }
                } else {
                    fall_detect_ticks_ = 0;
                }
            } else {
                fall_detect_ticks_ = 0;
            }
        } else {
            fall_detect_ticks_ = 0;
        }

        // ---- PASSIVE damping timer: auto fall recovery / action from RL loco --
        if (current_state_->state_name == FSMStateName::PASSIVE && standup_damping_pending_) {
            const int command = ctrl_interfaces_.control_inputs_.command;
            if (command == 1 || command == 2) {
                // Operator override: cancel recovery damping.  Any active action
                // goal was already aborted in the operator-override block above.
                standup_damping_pending_ = false;
                fall_damping_ticks_ = 0;
            } else {
                ++fall_damping_ticks_;
                if (fall_damping_ticks_ >= fall_damping_duration_ticks_) {
                    RCLCPP_INFO(get_node()->get_logger(), "PASSIVE damping complete -> start stand_up in RL phase");
                    beginStandUpInRL();
                    if (action_goal_active) {
                        standup_stage_ = StandUpStage::STAND_UP;
                    }
                } else {
                    next_state_name_ = FSMStateName::PASSIVE;
                }
            }
        }

        // ---- StandUp action succeeded when StateRL switched to locomotion ---
        if (action_goal_active && standup_stage_ == StandUpStage::STAND_UP && current_state_->state_name == FSMStateName::RL && state_rl_ && state_rl_->phaseIsLocomotion()) {
            finishStandupGoal(true, "stand_up stable; main motion model (slot 'rl') active");
            action_goal_active = false;
        }

        if (next_state_name_ != current_state_->state_name) {
            mode_ = FSMMode::CHANGE;
            next_state_ = getNextState(next_state_name_);
            RCLCPP_INFO(get_node()->get_logger(), "Switched from %s to %s", current_state_->state_name_string.c_str(), next_state_->state_name_string.c_str());
        }
    } else if (mode_ == FSMMode::CHANGE) {
        current_state_->exit();
        current_state_ = next_state_;

        current_state_->enter();
        mode_ = FSMMode::NORMAL;
        state_age_ticks_ = 0;
        fall_detect_ticks_ = 0;
        if (current_state_->state_name != FSMStateName::PASSIVE) {
            fall_damping_ticks_ = 0;
        }
        publishFsmState();
        publishRlPhase();
    }

    if (current_state_ && currentRlPhase() != last_published_rl_phase_) {
        publishRlPhase();
    }
    if (++fsm_state_publish_counter_ >= 100) {
        fsm_state_publish_counter_ = 0;
        publishFsmState();
        publishRlPhase();
    }

    // Action feedback at ~10 Hz.
    {
        std::shared_ptr<StandUpGoalHandle> goal;
        {
            std::lock_guard<std::mutex> lock(standup_mutex_);
            goal = standup_goal_;
        }
        if (goal) {
            const auto now = std::chrono::steady_clock::now();
            if (now - standup_last_feedback_ >= std::chrono::milliseconds(100)) {
                publishStandupFeedback();
                standup_last_feedback_ = now;
            }
        }
    }

    return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn LeggedGymController::on_init() {
    try {
        joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
        command_interface_types_ = auto_declare<std::vector<std::string>>("command_interfaces", command_interface_types_);
        state_interface_types_ = auto_declare<std::vector<std::string>>("state_interfaces", state_interface_types_);

        command_prefix_ = auto_declare<std::string>("command_prefix", command_prefix_);

        // imu sensor
        imu_name_ = auto_declare<std::string>("imu_name", imu_name_);
        imu_interface_types_ = auto_declare<std::vector<std::string>>("imu_interfaces", imu_interface_types_);

        // FIXEDDOWN legacy PD state; stand_pos is also the fallback default pose
        // for policies whose manifest does not define default_dof_pos.
        down_pos_ = auto_declare<std::vector<double>>("down_pos", down_pos_);
        stand_pos_ = auto_declare<std::vector<double>>("stand_pos", stand_pos_);
        stand_kp_ = auto_declare<double>("stand_kp", stand_kp_);
        stand_kd_ = auto_declare<double>("stand_kd", stand_kd_);
        passive_only_ = auto_declare<bool>("passive_only", passive_only_);

        // Joint count is config-driven: `joints` defines the controller's DOF.
        // Per-joint poses, when present, must have exactly that many values.
        if (joint_names_.empty()) {
            throw std::runtime_error("robot_control.yaml must define a non-empty 'joints' list for the RL controller");
        }
        const auto joint_count = joint_names_.size();
        if (!stand_pos_.empty() && stand_pos_.size() != joint_count) {
            throw std::runtime_error("stand_pos must contain one value per joint in 'joints' (expected " + std::to_string(joint_count) + ", got " + std::to_string(stand_pos_.size()) + ")");
        }
        if (!down_pos_.empty() && down_pos_.size() != joint_count) {
            throw std::runtime_error("down_pos must contain one value per joint in 'joints' (expected " + std::to_string(joint_count) + ", got " + std::to_string(down_pos_.size()) + ")");
        }

        // robot_control.yaml policy_models.<slot>.{folder,inference_backend,inference_model}.
        // Every configured slot is loaded once in on_configure; StateRL owns `rl`
        // (locomotion) and `stand` (stand_up phase); FIXEDDOWN may use `down`.
        robot_pkg_ = auto_declare<std::string>("robot_pkg", robot_pkg_);
        default_inference_backend_ = auto_declare<std::string>("inference_backend", default_inference_backend_);
        default_inference_model_ = auto_declare<std::string>("inference_model", default_inference_model_);

        // Discover every `policy_models.<slot>.*` configured in the robot
        // description package's robot_control.yaml. Slots are NOT a hardcoded
        // list: adding another training result only means adding a folder under
        // <robot_pkg>/config/ and a policy_models.<slot>.folder entry there; the
        // launch command stays the same. Keep rl/stand/down as compatibility
        // defaults when a parameter source does not expose overrides.
        std::set<std::string> policy_slots = {"rl", "stand", "down"};
        if (const auto parameters_interface = get_node()->get_node_parameters_interface()) {
            static const std::string prefix = "policy_models.";
            for (const auto& parameter : parameters_interface->get_parameter_overrides()) {
                const auto& name = parameter.first;
                if (name.rfind(prefix, 0) != 0) {
                    continue;
                }
                const auto rest = name.substr(prefix.size());
                const auto separator = rest.find('.');
                if (separator == std::string::npos || separator == 0) {
                    continue;
                }
                policy_slots.insert(rest.substr(0, separator));
            }
        }
        for (const auto& slot : policy_slots) {
            const std::string prefix = "policy_models." + slot + ".";
            const auto folder = auto_declare<std::string>(prefix + "folder", "");
            const auto backend = auto_declare<std::string>(prefix + "inference_backend", "");
            const auto model = auto_declare<std::string>(prefix + "inference_model", "");
            if (!folder.empty()) {
                policy_model_slots_[slot] = PolicyModelSlot{folder, backend, model};
            }
        }
        // Backward compatibility for legacy single-model configs:
        // `model_folder: X` maps to the `rl` slot when policy_models has no rl entry.
        const auto legacy_folder = auto_declare<std::string>("model_folder", "");
        if (!legacy_folder.empty() && policy_model_slots_.find("rl") == policy_model_slots_.end()) {
            RCLCPP_WARN(get_node()->get_logger(), "model_folder is deprecated; use policy_models.rl.folder instead (using '%s' for the rl slot)", legacy_folder.c_str());
            policy_model_slots_["rl"] = PolicyModelSlot{legacy_folder, "", ""};
        }

        if (!passive_only_ && policy_model_slots_.find("down") == policy_model_slots_.end() && down_pos_.size() != joint_count) {
            throw std::runtime_error(
                "down_pos with one value per joint is required when no 'down' policy slot is configured "
                "(used by the legacy FIXEDDOWN PD state)");
        }
        fall_recovery_enabled_ = auto_declare<bool>("fall_recovery.enabled", fall_recovery_enabled_);
        fall_gravity_z_threshold_ = auto_declare<double>("fall_recovery.gravity_z_threshold", fall_gravity_z_threshold_);
        fall_hold_seconds_ = auto_declare<double>("fall_recovery.hold_seconds", fall_hold_seconds_);
        fall_damping_seconds_ = auto_declare<double>("fall_recovery.damping_seconds", fall_damping_seconds_);
        if (fall_hold_seconds_ < 0.0 || fall_damping_seconds_ < 0.0) {
            throw std::runtime_error("fall_recovery hold_seconds/damping_seconds must be >= 0");
        }

        get_node()->get_parameter("update_rate", ctrl_interfaces_.frequency_);
        RCLCPP_INFO(get_node()->get_logger(), "Controller Update Rate: %d Hz", ctrl_interfaces_.frequency_);
        RCLCPP_INFO(get_node()->get_logger(), "RL joints: %zu (num_of_dofs is config-driven; '%s' from robot_control.yaml)", joint_names_.size(), joint_names_.front().c_str());
        if (passive_only_) {
            RCLCPP_INFO(get_node()->get_logger(),
                        "PASSIVE-only mode: no policy_models are loaded; FSM transitions, /control_input "
                        "commands and the StandUp action are disabled");
        } else {
            RCLCPP_INFO(get_node()->get_logger(),
                        "FSM: 3 states PASSIVE / FIXEDDOWN / RL; stand_up is an internal RL phase "
                        "(slot 'stand') -> locomotion (slot 'rl'); no FIXEDSTAND state");
            RCLCPP_INFO(get_node()->get_logger(), "Fall recovery: %s (gravity_z_threshold=%.2f, hold=%.2fs, damping=%.2fs -> PASSIVE -> RL stand_up -> RL locomotion)",
                        fall_recovery_enabled_ ? "enabled" : "disabled", fall_gravity_z_threshold_, fall_hold_seconds_, fall_damping_seconds_);
        }
        fall_detect_hold_ticks_ = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(fall_hold_seconds_ * ctrl_interfaces_.frequency_)));
        fall_damping_duration_ticks_ = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(fall_damping_seconds_ * ctrl_interfaces_.frequency_)));
        down_dwell_ticks_ = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(1.8 * ctrl_interfaces_.frequency_)));

        ctrl_component_.node_ = get_node();
    } catch (const std::exception& e) {
        fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedGymController::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
    try {
        if (passive_only_) {
            RCLCPP_INFO(get_node()->get_logger(), "PASSIVE-only mode: skipping RL policy model loading");
        } else {
            if (policy_model_slots_.find("rl") == policy_model_slots_.end()) {
                throw std::runtime_error("policy_models must define the 'rl' slot, e.g. policy_models.rl.folder: walk_natural");
            }
            const std::filesystem::path models_root = std::filesystem::path(ament_index_cpp::get_package_share_directory(robot_pkg_)) / "config";
            ctrl_component_.model_manager_ = std::make_shared<RLModelManager>(models_root, joint_names_, stand_pos_, policy_model_slots_, default_inference_backend_, default_inference_model_);

            std::ostringstream slots_text;
            for (auto it = policy_model_slots_.begin(); it != policy_model_slots_.end(); ++it) {
                if (it != policy_model_slots_.begin()) slots_text << ", ";
                slots_text << it->first << "=" << it->second.folder;
            }
            std::ostringstream loaded_text;
            const auto loaded = ctrl_component_.model_manager_->loadedModels();
            for (std::size_t i = 0; i < loaded.size(); ++i) {
                if (i != 0) loaded_text << ", ";
                loaded_text << loaded[i];
            }
            RCLCPP_INFO(get_node()->get_logger(), "RL policy model root: %s; configured slots: [%s]", models_root.c_str(), slots_text.str().c_str());
            RCLCPP_INFO(get_node()->get_logger(), "Loaded all configured RL policy models at startup: [%s]", loaded_text.str().c_str());
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize RL policy models: %s", e.what());
        ctrl_component_.model_manager_.reset();
        return CallbackReturn::ERROR;
    }

    control_input_subscription_ = get_node()->create_subscription<control_input_msgs::msg::Inputs>("/control_input", 10, [this](const control_input_msgs::msg::Inputs::SharedPtr msg) {
        // Handle message
        ctrl_interfaces_.control_inputs_.command = msg->command;
        ctrl_interfaces_.control_inputs_.lx = msg->lx;
        ctrl_interfaces_.control_inputs_.ly = msg->ly;
        ctrl_interfaces_.control_inputs_.rx = msg->rx;
        ctrl_interfaces_.control_inputs_.ry = msg->ry;
    });

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedGymController::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!passive_only_ && !ctrl_component_.model_manager_) {
        RCLCPP_ERROR(get_node()->get_logger(), "No RL model manager configured; run on_configure first");
        return CallbackReturn::ERROR;
    }
    // clear out vectors in case of restart
    ctrl_interfaces_.clear();

    // assign command interfaces
    for (auto& interface : command_interfaces_) {
        std::string interface_name = interface.get_interface_name();
        if (const size_t pos = interface_name.find('/'); pos != std::string::npos) {
            command_interface_map_[interface_name.substr(pos + 1)]->push_back(interface);
        } else {
            command_interface_map_[interface_name]->push_back(interface);
        }
    }

    // assign state interfaces
    for (auto& interface : state_interfaces_) {
        if (interface.get_prefix_name() == imu_name_) {
            ctrl_interfaces_.imu_state_interface_.emplace_back(interface);
        } else {
            state_interface_map_[interface.get_interface_name()]->push_back(interface);
        }
    }

    // Three FSM states only: PASSIVE / FIXEDDOWN / RL.
    // The model-based stand_up policy is NOT an FSM state; it is StateRL's
    // internal stand_up phase, started through the StandUp action or automatic
    // fall recovery, and hands over to the main motion model (slot `rl`) when
    // stable.
    state_list_.passive = std::make_shared<StatePassive>(ctrl_interfaces_);
    if (!passive_only_) {
        if (ctrl_component_.model_manager_->hasSlot("down")) {
            state_list_.fixedDown = std::make_shared<PolicyState>(ctrl_interfaces_, ctrl_component_, FSMStateName::FIXEDDOWN, "fixed down", "down", PolicyTransition::DOWN);
            RCLCPP_INFO(get_node()->get_logger(), "FSM fixed down state: model-driven (policy slot 'down')");
        } else {
            // RL controller has no FIXEDSTAND state: command 2 after the dwell stays
            // in FIXEDDOWN (allow_stand_transition=false).
            state_list_.fixedDown = std::make_shared<StateFixedDown>(ctrl_interfaces_, down_pos_, stand_kp_, stand_kd_, false);
            RCLCPP_INFO(get_node()->get_logger(), "FSM fixed down state: legacy PD (no 'down' policy slot configured)");
        }
        try {
            state_rl_ = std::make_shared<StateRL>(ctrl_interfaces_, ctrl_component_);
            state_list_.rl = state_rl_;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize RL state (stand_up/locomotion phases): %s", e.what());
            return CallbackReturn::ERROR;
        }
        RCLCPP_INFO(get_node()->get_logger(),
                    "FSM states: [passive, fixed down, rl]; RL phases: [stand_up%s, locomotion]; "
                    "stand_up is entered through the StandUp action or fall recovery",
                    state_rl_->hasStandUpModel() ? "" : " (unavailable: no 'stand' slot)");
    } else {
        RCLCPP_INFO(get_node()->get_logger(), "PASSIVE-only mode: FSM starts in PASSIVE and stays there; no policy states / StandUp action");
    }

    // Initialize FSM
    current_state_ = state_list_.passive;
    current_state_->enter();
    next_state_ = current_state_;
    next_state_name_ = current_state_->state_name;
    mode_ = FSMMode::NORMAL;

    state_age_ticks_ = 0;
    fall_detect_ticks_ = 0;
    fall_damping_ticks_ = 0;
    standup_damping_pending_ = false;
    standup_stage_ = StandUpStage::NONE;
    {
        std::lock_guard<std::mutex> lock(standup_mutex_);
        standup_goal_.reset();
        standup_goal_pending_ = false;
        standup_goal_cancel_ = false;
    }
    standup_action_active_.store(false);

    fsm_state_publisher_ = get_node()->create_publisher<std_msgs::msg::String>("/rl_quadruped_controller/fsm_state", rclcpp::QoS(1).transient_local());
    rl_phase_publisher_ = get_node()->create_publisher<std_msgs::msg::String>("/rl_quadruped_controller/rl_phase", rclcpp::QoS(1).transient_local());
    last_published_rl_phase_.clear();
    publishFsmState();
    publishRlPhase();

    if (!passive_only_ && state_rl_ && state_rl_->hasStandUpModel()) {
        standup_action_active_.store(true);
        standup_action_server_ = rclcpp_action::create_server<StandUpAction>(
            get_node(), "/rl_quadruped_controller/stand_up",
            [this](const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const StandUpAction::Goal> goal) { return handleStandUpGoal(uuid, std::move(goal)); },
            [this](const std::shared_ptr<StandUpGoalHandle> goal_handle) { return handleStandUpCancel(goal_handle); },
            [this](std::shared_ptr<StandUpGoalHandle> goal_handle) { handleStandUpAccepted(std::move(goal_handle)); });
        RCLCPP_INFO(get_node()->get_logger(),
                    "StandUp action server ready: /rl_quadruped_controller/stand_up "
                    "(control_input_msgs/action/StandUp; feedback + cancel)");
    } else if (!passive_only_) {
        RCLCPP_WARN(get_node()->get_logger(), "StandUp action and automatic fall recovery disabled: policy_models.stand is not configured");
    }

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedGymController::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
    // Abort an active StandUp action first so no client waits forever.
    standup_action_active_.store(false);
    finishStandupGoal(false, "controller deactivated");
    {
        std::lock_guard<std::mutex> lock(standup_mutex_);
        standup_goal_pending_ = false;
        standup_goal_cancel_ = false;
    }
    standup_action_server_.reset();
    standup_damping_pending_ = false;
    fall_detect_ticks_ = 0;
    fall_damping_ticks_ = 0;

    // Stop worker threads / reset the active FSM state before interfaces are
    // released. (Deactivating while in RL must not leave the 50 Hz sampler
    // and inference threads running against stale queued frames.)
    if (current_state_) {
        current_state_->exit();
    }
    release_interfaces();
    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedGymController::on_cleanup(const rclcpp_lifecycle::State& previous_state) { return ControllerInterface::on_cleanup(previous_state); }

controller_interface::CallbackReturn LeggedGymController::on_shutdown(const rclcpp_lifecycle::State& previous_state) { return ControllerInterface::on_shutdown(previous_state); }

controller_interface::CallbackReturn LeggedGymController::on_error(const rclcpp_lifecycle::State& previous_state) { return ControllerInterface::on_error(previous_state); }

std::shared_ptr<FSMState> LeggedGymController::getNextState(const FSMStateName stateName) const {
    switch (stateName) {
        case FSMStateName::INVALID:
            return state_list_.invalid;
        case FSMStateName::PASSIVE:
            return state_list_.passive;
        case FSMStateName::FIXEDDOWN:
            return state_list_.fixedDown;
        case FSMStateName::RL:
            return state_list_.rl;
        default:
            return state_list_.invalid;
    }
}
}  // namespace rl_quadruped_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rl_quadruped_controller::LeggedGymController, controller_interface::ControllerInterface);
