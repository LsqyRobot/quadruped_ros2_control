//
// Unitree G1 (29-DoF) ros2_control hardware interface implementation.
//

#include "hardware_unitree_sdk2/HardwareUnitreeG1.h"

#include <array>
#include <cstddef>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <string>
#include <utility>

#include "crc32.h"

namespace {

// G1 29-DoF unitree_hg motor order (see unitree_robots/g1/g1_joint_index_dds.md).
// The joint names match the official g1_29dof_rev_1_0 URDF.
constexpr std::array<const char*, 29> kG1JointNames = {
    "left_hip_pitch_joint",     "left_hip_roll_joint",   "left_hip_yaw_joint",     "left_knee_joint",           "left_ankle_pitch_joint",     "left_ankle_roll_joint",
    "right_hip_pitch_joint",    "right_hip_roll_joint",  "right_hip_yaw_joint",    "right_knee_joint",          "right_ankle_pitch_joint",    "right_ankle_roll_joint",
    "waist_yaw_joint",          "waist_roll_joint",      "waist_pitch_joint",      "left_shoulder_pitch_joint", "left_shoulder_roll_joint",   "left_shoulder_yaw_joint",
    "left_elbow_joint",         "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",      "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint",     "right_wrist_roll_joint", "right_wrist_pitch_joint",   "right_wrist_yaw_joint",
};

int g1MotorIndex(const std::string& joint_name) {
    for (std::size_t i = 0; i < kG1JointNames.size(); ++i) {
        if (joint_name == kG1JointNames[i]) {
            return static_cast<int>(i);
        }
    }
    throw std::invalid_argument("Unsupported G1 joint name: " + joint_name);
}

}  // namespace

hardware_interface::CallbackReturn HardwareUnitreeG1::on_init(const hardware_interface::HardwareInfo& info) {
    if (SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (info_.joints.size() != kG1JointNames.size()) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_unitree_sdk2"), "HardwareUnitreeG1 supports only the G1 29-DoF model (29 joints); got %zu joints", info_.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }
    if (info_.sensors.empty() || info_.sensors[0].name != "imu_sensor" || info_.sensors[0].state_interfaces.size() != kImuCount) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_unitree_sdk2"), "HardwareUnitreeG1 requires the imu_sensor with 10 state interfaces");
        return hardware_interface::CallbackReturn::ERROR;
    }

    joint_torque_command_.assign(kMotorCount, 0.0);
    joint_position_command_.assign(kMotorCount, 0.0);
    joint_velocities_command_.assign(kMotorCount, 0.0);
    joint_kp_command_.assign(kMotorCount, 0.0);
    // Safe default before the controller claims commands and enters PASSIVE:
    // zero stiffness, light joint damping. StatePassive::enter() sets kd=1 too.
    joint_kd_command_.assign(kMotorCount, 1.0);

    joint_position_.assign(kMotorCount, 0.0);
    joint_velocities_.assign(kMotorCount, 0.0);
    joint_effort_.assign(kMotorCount, 0.0);
    imu_states_.assign(kImuCount, 0.0);

    for (const auto& joint : info_.joints) {
        (void)g1MotorIndex(joint.name);  // fail early on an unknown/unsupported joint
        for (const auto& state_interface : joint.state_interfaces) {
            joint_interfaces_[state_interface.name].push_back(joint.name);
        }
    }

    if (const auto it = info.hardware_parameters.find("network_interface"); it != info.hardware_parameters.end()) {
        network_interface_ = it->second;
    }
    if (const auto it = info.hardware_parameters.find("domain"); it != info.hardware_parameters.end()) {
        domain_ = std::stoi(it->second);
    }

    RCLCPP_INFO(rclcpp::get_logger("hardware_unitree_sdk2"), "HardwareUnitreeG1: network_interface: %s, domain: %d, joints: %zu, protocol: unitree_hg", network_interface_.c_str(), domain_,
                info_.joints.size());

    unitree::robot::ChannelFactory::Instance()->Init(domain_, network_interface_);

    low_cmd_publisher_ = std::make_shared<unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_>>("rt/lowcmd");
    low_cmd_publisher_->InitChannel();

    low_state_subscriber_ = std::make_shared<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>>("rt/lowstate");
    low_state_subscriber_->InitChannel([this](auto&& message) { lowStateMessageHandle(std::forward<decltype(message)>(message)); }, 1);

    initLowCmd();
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> HardwareUnitreeG1::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    for (const auto& joint_name : joint_interfaces_["position"]) {
        state_interfaces.emplace_back(joint_name, "position", &joint_position_[g1MotorIndex(joint_name)]);
    }
    for (const auto& joint_name : joint_interfaces_["velocity"]) {
        state_interfaces.emplace_back(joint_name, "velocity", &joint_velocities_[g1MotorIndex(joint_name)]);
    }
    for (const auto& joint_name : joint_interfaces_["effort"]) {
        state_interfaces.emplace_back(joint_name, "effort", &joint_effort_[g1MotorIndex(joint_name)]);
    }

    for (std::size_t i = 0; i < info_.sensors[0].state_interfaces.size(); ++i) {
        state_interfaces.emplace_back(info_.sensors[0].name, info_.sensors[0].state_interfaces[i].name, &imu_states_[i]);
    }
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> HardwareUnitreeG1::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    for (const auto& joint_name : joint_interfaces_["position"]) {
        command_interfaces.emplace_back(joint_name, "position", &joint_position_command_[g1MotorIndex(joint_name)]);
    }
    for (const auto& joint_name : joint_interfaces_["velocity"]) {
        command_interfaces.emplace_back(joint_name, "velocity", &joint_velocities_command_[g1MotorIndex(joint_name)]);
    }
    for (const auto& joint_name : joint_interfaces_["effort"]) {
        const int index = g1MotorIndex(joint_name);
        command_interfaces.emplace_back(joint_name, "effort", &joint_torque_command_[index]);
        command_interfaces.emplace_back(joint_name, "kp", &joint_kp_command_[index]);
        command_interfaces.emplace_back(joint_name, "kd", &joint_kd_command_[index]);
    }
    return command_interfaces;
}

hardware_interface::return_type HardwareUnitreeG1::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    for (std::size_t i = 0; i < kMotorCount; ++i) {
        joint_position_[i] = low_state_.motor_state()[i].q();
        joint_velocities_[i] = low_state_.motor_state()[i].dq();
        joint_effort_[i] = low_state_.motor_state()[i].tau_est();
    }

    // IMUState_ quaternion is [w, x, y, z], same order as the Go2 hardware.
    imu_states_[0] = low_state_.imu_state().quaternion()[0];
    imu_states_[1] = low_state_.imu_state().quaternion()[1];
    imu_states_[2] = low_state_.imu_state().quaternion()[2];
    imu_states_[3] = low_state_.imu_state().quaternion()[3];
    imu_states_[4] = low_state_.imu_state().gyroscope()[0];
    imu_states_[5] = low_state_.imu_state().gyroscope()[1];
    imu_states_[6] = low_state_.imu_state().gyroscope()[2];
    imu_states_[7] = low_state_.imu_state().accelerometer()[0];
    imu_states_[8] = low_state_.imu_state().accelerometer()[1];
    imu_states_[9] = low_state_.imu_state().accelerometer()[2];
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type HardwareUnitreeG1::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    low_cmd_.mode_pr() = 0;
    low_cmd_.mode_machine() = low_state_.mode_machine();

    for (std::size_t i = 0; i < kMotorCount; ++i) {
        auto& motor = low_cmd_.motor_cmd()[i];
        motor.mode() = i < kG1JointNames.size() ? 1 : 0;
        motor.q() = static_cast<float>(joint_position_command_[i]);
        motor.dq() = static_cast<float>(joint_velocities_command_[i]);
        motor.kp() = static_cast<float>(joint_kp_command_[i]);
        motor.kd() = static_cast<float>(joint_kd_command_[i]);
        motor.tau() = static_cast<float>(joint_torque_command_[i]);
    }

    low_cmd_.crc() = crc32_core(reinterpret_cast<uint32_t*>(&low_cmd_), (sizeof(unitree_hg::msg::dds_::LowCmd_) >> 2) - 1);
    low_cmd_publisher_->Write(low_cmd_);
    return hardware_interface::return_type::OK;
}

void HardwareUnitreeG1::initLowCmd() {
    low_cmd_ = unitree_hg::msg::dds_::LowCmd_();
    low_cmd_.mode_pr() = 0;
    for (std::size_t i = 0; i < kMotorCount; ++i) {
        auto& motor = low_cmd_.motor_cmd()[i];
        motor.mode() = 0;
        motor.q() = 0.0F;
        motor.dq() = 0.0F;
        motor.kp() = 0.0F;
        motor.kd() = 0.0F;
        motor.tau() = 0.0F;
    }
    for (std::size_t i = 0; i < kG1JointNames.size(); ++i) {
        auto& motor = low_cmd_.motor_cmd()[i];
        motor.mode() = 1;
        motor.kd() = 1.0F;
    }
}

void HardwareUnitreeG1::lowStateMessageHandle(const void* message) { low_state_ = *static_cast<const unitree_hg::msg::dds_::LowState_*>(message); }

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(HardwareUnitreeG1, hardware_interface::SystemInterface)
