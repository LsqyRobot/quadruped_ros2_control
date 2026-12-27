//
// Unitree G1 (29-DoF) ros2_control hardware interface.
//
// Passive-only bringup step: exposes the 29 joints and the IMU through the
// unitree_hg LowCmd/LowState DDS interface (unitree_mujoco's G1Bridge is the
// simulator peer). No foot force/odometer interfaces are provided.
//

#ifndef HARDWAREUNITREEG1_H
#define HARDWAREUNITREEG1_H

#include <cstddef>
#include <string>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unordered_map>
#include <vector>

#include "hardware_interface/system_interface.hpp"

class HardwareUnitreeG1 final : public hardware_interface::SystemInterface {
   public:
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

   protected:
    // unitree_hg LowCmd_/LowState_ hold 35 motor slots; G1 29-DoF uses 0..28.
    static constexpr std::size_t kMotorCount = 35;
    static constexpr std::size_t kImuCount = 10;

    std::vector<double> joint_torque_command_;
    std::vector<double> joint_position_command_;
    std::vector<double> joint_velocities_command_;
    std::vector<double> joint_kp_command_;
    std::vector<double> joint_kd_command_;

    std::vector<double> joint_position_;
    std::vector<double> joint_velocities_;
    std::vector<double> joint_effort_;

    std::vector<double> imu_states_;

    std::unordered_map<std::string, std::vector<std::string>> joint_interfaces_ = {{"position", {}}, {"velocity", {}}, {"effort", {}}};

    void initLowCmd();
    void lowStateMessageHandle(const void* message);

    unitree_hg::msg::dds_::LowCmd_ low_cmd_{};
    unitree_hg::msg::dds_::LowState_ low_state_{};

    std::string network_interface_ = "lo";
    int domain_ = 1;

    unitree::robot::ChannelPublisherPtr<unitree_hg::msg::dds_::LowCmd_> low_cmd_publisher_;
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> low_state_subscriber_;
};

#endif  // HARDWAREUNITREEG1_H
