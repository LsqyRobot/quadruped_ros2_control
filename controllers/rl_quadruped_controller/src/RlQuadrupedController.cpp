//
// Created by tlab-uav on 24-10-4.
//

#include "rl_quadruped_controller/RlQuadrupedController.h"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <filesystem>
#include <sstream>

#include "rl_quadruped_controller/model/RLModelManager.h"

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

controller_interface::return_type LeggedGymController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
    if (mode_ == FSMMode::NORMAL) {
        current_state_->run(time, period);
        next_state_name_ = current_state_->checkChange();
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

        // Policy model manager settings. Models live under
        // <robot_pkg share>/config/<model_folder>; each folder has config.yaml.
        robot_pkg_ = auto_declare<std::string>("robot_pkg", robot_pkg_);
        initial_model_ = auto_declare<std::string>("model_folder", initial_model_);
        default_inference_backend_ = auto_declare<std::string>("inference_backend", default_inference_backend_);
        default_inference_model_ = auto_declare<std::string>("inference_model", default_inference_model_);
        model_request_topic_ = auto_declare<std::string>("model_request_topic", model_request_topic_);

        get_node()->get_parameter("update_rate", ctrl_interfaces_.frequency_);
        RCLCPP_INFO(get_node()->get_logger(), "Controller Update Rate: %d Hz", ctrl_interfaces_.frequency_);

        ctrl_component_.node_ = get_node();
    } catch (const std::exception& e) {
        fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeggedGymController::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
    model_request_subscription_.reset();
    try {
        const std::filesystem::path models_root =
            std::filesystem::path(ament_index_cpp::get_package_share_directory(robot_pkg_)) / "config";
        ctrl_component_.model_manager_ = std::make_shared<RLModelManager>(
            models_root, joint_names_, stand_pos_, default_inference_backend_, default_inference_model_);

        const auto available = ctrl_component_.model_manager_->availableModels();
        std::ostringstream names;
        for (std::size_t i = 0; i < available.size(); ++i) {
            if (i != 0) names << ", ";
            names << available[i];
        }
        RCLCPP_INFO(get_node()->get_logger(), "RL policy model root: %s; available models: [%s]",
                    models_root.c_str(), names.str().c_str());
        RCLCPP_INFO(get_node()->get_logger(), "Loading initial RL policy model '%s' (default backend '%s')",
                    initial_model_.c_str(), default_inference_backend_.c_str());
        ctrl_component_.model_manager_->activateNow(initial_model_);
        const auto active = ctrl_component_.model_manager_->activeModel();
        RCLCPP_INFO(get_node()->get_logger(), "Initial RL policy model '%s' loaded with backend '%s'",
                    active ? active->config.id.c_str() : initial_model_.c_str(),
                    active ? active->backend_name.c_str() : "?");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize RL policy model manager: %s", e.what());
        ctrl_component_.model_manager_.reset();
        return CallbackReturn::ERROR;
    }

    model_request_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
        model_request_topic_, 10, [this](const std_msgs::msg::String::SharedPtr msg) {
            RCLCPP_INFO(get_node()->get_logger(), "RL policy model switch requested: '%s'", msg->data.c_str());
            try {
                ctrl_component_.model_manager_->requestSwitch(msg->data);
            } catch (const std::exception& e) {
                RCLCPP_ERROR(get_node()->get_logger(), "RL policy model switch rejected: %s", e.what());
            }
        });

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

    // Create FSM List
    state_list_.passive = std::make_shared<StatePassive>(ctrl_interfaces_);
    state_list_.fixedDown = std::make_shared<StateFixedDown>(ctrl_interfaces_, down_pos_, stand_kp_, stand_kd_);
    state_list_.fixedStand = std::make_shared<StateFixedStand>(ctrl_interfaces_, stand_pos_, stand_kp_, stand_kd_);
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

controller_interface::CallbackReturn LeggedGymController::on_cleanup(const rclcpp_lifecycle::State& previous_state) {
    model_request_subscription_.reset();
    return ControllerInterface::on_cleanup(previous_state);
}

controller_interface::CallbackReturn LeggedGymController::on_shutdown(const rclcpp_lifecycle::State& previous_state) {
    model_request_subscription_.reset();
    return ControllerInterface::on_shutdown(previous_state);
}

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
