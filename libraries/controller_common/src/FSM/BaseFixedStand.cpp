//
// Created by biao on 24-9-10.
//

#include "controller_common/FSM/BaseFixedStand.h"

#include <cmath>
#include <stdexcept>
#include <string>

BaseFixedStand::BaseFixedStand(CtrlInterfaces& ctrl_interfaces, const std::vector<double>& target_pos,
                               const double kp,
                               const double kd)
    : FSMState(FSMStateName::FIXEDSTAND, "fixed stand", ctrl_interfaces),
      kp_(kp), kd_(kd)
{
    const auto joint_count = ctrl_interfaces_.joint_position_state_interface_.size();
    if (target_pos.size() != joint_count ||
        ctrl_interfaces_.joint_position_command_interface_.size() != joint_count)
    {
        throw std::runtime_error(
            "BaseFixedStand: target pose must contain one value per configured joint (expected " +
            std::to_string(joint_count) + ", got " + std::to_string(target_pos.size()) + ")");
    }
    target_pos_ = target_pos;
    start_pos_.assign(joint_count, 0.0);
    duration_ = ctrl_interfaces_.frequency_ * 1.2;
}

void BaseFixedStand::enter()
{
    for (std::size_t i = 0; i < start_pos_.size(); i++)
    {
        start_pos_[i] = ctrl_interfaces_.joint_position_state_interface_[i].get().get_value();
    }
    for (std::size_t i = 0; i < target_pos_.size(); i++)
    {
        ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(start_pos_[i]);
        ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(0.0);
        ctrl_interfaces_.joint_torque_command_interface_[i].get().set_value(0.0);
        ctrl_interfaces_.joint_kp_command_interface_[i].get().set_value(kp_);
        ctrl_interfaces_.joint_kd_command_interface_[i].get().set_value(kd_);
    }
    ctrl_interfaces_.control_inputs_.command = 0;
}

void BaseFixedStand::run(const rclcpp::Time&/*time*/, const rclcpp::Duration&/*period*/)
{
    percent_ += 1 / duration_;
    phase = std::tanh(percent_);
    for (std::size_t i = 0; i < target_pos_.size(); i++)
    {
        ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(
            phase * target_pos_[i] + (1 - phase) * start_pos_[i]);
    }
}

void BaseFixedStand::exit()
{
    percent_ = 0;
}

FSMStateName BaseFixedStand::checkChange()
{
    if (percent_ < 1.5)
    {
        return FSMStateName::FIXEDSTAND;
    }
    switch (ctrl_interfaces_.control_inputs_.command)
    {
    case 1:
        return FSMStateName::PASSIVE;
    case 2:
        return FSMStateName::FIXEDDOWN;
    default:
        return FSMStateName::FIXEDSTAND;
    }
}
