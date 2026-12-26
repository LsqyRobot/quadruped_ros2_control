//
// Created by tlab-uav on 24-10-4.
//

#include "rl_quadruped_controller/RlQuadrupedController.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <filesystem>
#include <set>
#include <sstream>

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

controller_interface::return_type LeggedGymController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
    if (mode_ == FSMMode::NORMAL) {
        current_state_->run(time, period);
        next_state_name_ = current_state_->checkChange();

        if (fall_recovery_enabled_) {
            const int command = ctrl_interfaces_.control_inputs_.command;
            if (current_state_->state_name == FSMStateName::RL && command != 1 && command != 2) {
                // Sustained non-upright orientation in RL => fall. Ignore manual
                // PASSIVE (1) / FIXEDDOWN (2) commands; brief tilts in jumps do
                // not trigger because the condition must hold fall_hold_seconds_.
                if (projectedGravityZ() > fall_gravity_z_threshold_) {
                    ++fall_detect_ticks_;
                    if (fall_detect_ticks_ >= fall_detect_hold_ticks_) {
                        RCLCPP_WARN(get_node()->get_logger(),
                                    "Fall detected in RL (projected_gravity_z=%.3f > %.3f for >= %.2f s): "
                                    "entering PASSIVE damping before calling stand_up",
                                    projectedGravityZ(), fall_gravity_z_threshold_, fall_hold_seconds_);
                        next_state_name_ = FSMStateName::PASSIVE;
                        fall_recovery_pending_ = true;
                        fall_detect_ticks_ = 0;
                        fall_damping_ticks_ = 0;
                    }
                } else {
                    fall_detect_ticks_ = 0;
                }
            } else if (current_state_->state_name == FSMStateName::PASSIVE && fall_recovery_pending_) {
                if (command == 1 || command == 2) {
                    // Explicit operator override: stay passive or go fixed down.
                    fall_recovery_pending_ = false;
                    fall_damping_ticks_ = 0;
                } else {
                    ++fall_damping_ticks_;
                    if (fall_damping_ticks_ >= fall_damping_duration_ticks_) {
                        RCLCPP_INFO(get_node()->get_logger(),
                                    "Fall recovery: PASSIVE damping complete -> FIXEDSTAND (stand_up model)");
                        next_state_name_ = FSMStateName::FIXEDSTAND;
                        fall_recovery_pending_ = false;
                        fall_damping_ticks_ = 0;
                    } else {
                        next_state_name_ = FSMStateName::PASSIVE;
                    }
                }
            } else {
                fall_detect_ticks_ = 0;
                if (current_state_->state_name != FSMStateName::PASSIVE) {
                    fall_recovery_pending_ = false;
                }
            }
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
        fall_detect_ticks_ = 0;
        if (current_state_->state_name != FSMStateName::PASSIVE) {
            fall_damping_ticks_ = 0;
        }
        publishFsmState();
    }

    if (++fsm_state_publish_counter_ >= 100) {
        fsm_state_publish_counter_ = 0;
        publishFsmState();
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

        // Fixed down/stand legacy PD states and fallback default pose for policies
        // whose manifest does not define default_dof_pos.
        down_pos_ = auto_declare<std::vector<double>>("down_pos", down_pos_);
        stand_pos_ = auto_declare<std::vector<double>>("stand_pos", stand_pos_);
        stand_kp_ = auto_declare<double>("stand_kp", stand_kp_);
        stand_kd_ = auto_declare<double>("stand_kd", stand_kd_);

        // robot_control.yaml policy_models.<slot>.{folder,inference_backend,inference_model}.
        // Every configured slot is loaded once in on_configure; FSM states own their slot.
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
        // Backward compatibility for the old single-model configs (e.g. gazebo.yaml):
        // `model_folder: X` maps to the `rl` slot when policy_models has no rl entry.
        const auto legacy_folder = auto_declare<std::string>("model_folder", "");
        if (!legacy_folder.empty() && policy_model_slots_.find("rl") == policy_model_slots_.end()) {
            RCLCPP_WARN(get_node()->get_logger(), "model_folder is deprecated; use policy_models.rl.folder instead (using '%s' for the rl slot)", legacy_folder.c_str());
            policy_model_slots_["rl"] = PolicyModelSlot{legacy_folder, "", ""};
        }

        fall_recovery_enabled_ = auto_declare<bool>("fall_recovery.enabled", fall_recovery_enabled_);
        fall_gravity_z_threshold_ =
            auto_declare<double>("fall_recovery.gravity_z_threshold", fall_gravity_z_threshold_);
        fall_hold_seconds_ = auto_declare<double>("fall_recovery.hold_seconds", fall_hold_seconds_);
        fall_damping_seconds_ = auto_declare<double>("fall_recovery.damping_seconds", fall_damping_seconds_);
        if (fall_hold_seconds_ < 0.0 || fall_damping_seconds_ < 0.0) {
            throw std::runtime_error("fall_recovery hold_seconds/damping_seconds must be >= 0");
        }

        get_node()->get_parameter("update_rate", ctrl_interfaces_.frequency_);
        RCLCPP_INFO(get_node()->get_logger(), "Controller Update Rate: %d Hz", ctrl_interfaces_.frequency_);
        RCLCPP_INFO(get_node()->get_logger(),
                    "Fall recovery: %s (gravity_z_threshold=%.2f, hold=%.2fs, damping=%.2fs -> PASSIVE -> stand_up)",
                    fall_recovery_enabled_ ? "enabled" : "disabled", fall_gravity_z_threshold_,
                    fall_hold_seconds_, fall_damping_seconds_);
        fall_detect_hold_ticks_ = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::lround(fall_hold_seconds_ * ctrl_interfaces_.frequency_)));
        fall_damping_duration_ticks_ = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::lround(fall_damping_seconds_ * ctrl_interfaces_.frequency_)));

        ctrl_component_.node_ = get_node();
    } catch (const std::exception& e) {
        fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedGymController::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
    try {
        if (policy_model_slots_.find("rl") == policy_model_slots_.end()) {
            throw std::runtime_error("policy_models must define the 'rl' slot, e.g. policy_models.rl.folder: himloco");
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
    if (!ctrl_component_.model_manager_) {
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

    // Create FSM List. Every model-driven state binds its own policy slot from the
    // manager loaded at on_configure; fixed down/stand fall back to legacy PD states
    // when no `down`/`stand` policy slot was configured.
    state_list_.passive = std::make_shared<StatePassive>(ctrl_interfaces_);
    if (ctrl_component_.model_manager_->hasSlot("down")) {
        state_list_.fixedDown = std::make_shared<PolicyState>(ctrl_interfaces_, ctrl_component_, FSMStateName::FIXEDDOWN, "fixed down", "down", PolicyTransition::DOWN);
        RCLCPP_INFO(get_node()->get_logger(), "FSM fixed down state: model-driven (policy slot 'down')");
    } else {
        state_list_.fixedDown = std::make_shared<StateFixedDown>(ctrl_interfaces_, down_pos_, stand_kp_, stand_kd_);
        RCLCPP_INFO(get_node()->get_logger(), "FSM fixed down state: legacy PD (no 'down' policy slot configured)");
    }
    if (ctrl_component_.model_manager_->hasSlot("stand")) {
        state_list_.fixedStand = std::make_shared<PolicyState>(ctrl_interfaces_, ctrl_component_, FSMStateName::FIXEDSTAND, "fixed stand", "stand", PolicyTransition::STAND);
        RCLCPP_INFO(get_node()->get_logger(), "FSM fixed stand state: model-driven (policy slot 'stand')");
    } else {
        state_list_.fixedStand = std::make_shared<StateFixedStand>(ctrl_interfaces_, stand_pos_, stand_kp_, stand_kd_);
        RCLCPP_INFO(get_node()->get_logger(), "FSM fixed stand state: legacy PD (no 'stand' policy slot configured)");
    }
    try {
        state_list_.rl = std::make_shared<StateRL>(ctrl_interfaces_, ctrl_component_);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize RL observation/inference pipeline: %s", e.what());
        return CallbackReturn::ERROR;
    }

    // Initialize FSM
    current_state_ = state_list_.passive;
    current_state_->enter();
    next_state_ = current_state_;
    next_state_name_ = current_state_->state_name;
    mode_ = FSMMode::NORMAL;

    fsm_state_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
        "/rl_quadruped_controller/fsm_state", rclcpp::QoS(1).transient_local());
    publishFsmState();

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedGymController::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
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
        case FSMStateName::FIXEDSTAND:
            return state_list_.fixedStand;
        case FSMStateName::RL:
            return state_list_.rl;
        default:
            return state_list_.invalid;
    }
}
}  // namespace rl_quadruped_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rl_quadruped_controller::LeggedGymController, controller_interface::ControllerInterface);
