//
// Created by tlab-uav on 24-9-11.
//

#include "controller_common/FSM/StateFixedDown.h"

#include <cmath>
#include <stdexcept>
#include <string>

StateFixedDown::StateFixedDown(CtrlInterfaces& ctrl_interfaces,
                               const std::vector<double>& target_pos,
                               const double kp,
                               const double kd,
                               const bool allow_stand_transition)
    : FSMState(FSMStateName::FIXEDDOWN, "fixed down", ctrl_interfaces),
      kp_(kp), kd_(kd), allow_stand_transition_(allow_stand_transition)
{
    const auto joint_count = ctrl_interfaces_.joint_position_state_interface_.size();
    if (target_pos.size() != joint_count ||
        ctrl_interfaces_.joint_position_command_interface_.size() != joint_count)
    {
        throw std::runtime_error(
            "StateFixedDown: target pose must contain one value per configured joint (expected " +
            std::to_string(joint_count) + ", got " + std::to_string(target_pos.size()) + ")");
    }
    target_pos_ = target_pos;
    start_pos_.assign(joint_count, 0.0);
    duration_ = ctrl_interfaces_.frequency_ * 1.2;
}

void StateFixedDown::enter()
{
    for (std::size_t i = 0; i < start_pos_.size(); i++)
    {
        start_pos_[i] = ctrl_interfaces_.joint_position_state_interface_[i].get().get_value();
    }
    ctrl_interfaces_.control_inputs_.command = 0;
    for (std::size_t i = 0; i < target_pos_.size(); i++)
    {
        ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(start_pos_[i]);
        ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(0.0);
        ctrl_interfaces_.joint_torque_command_interface_[i].get().set_value(0.0);
        ctrl_interfaces_.joint_kp_command_interface_[i].get().set_value(kp_);
        ctrl_interfaces_.joint_kd_command_interface_[i].get().set_value(kd_);
    }
}

void StateFixedDown::run(const rclcpp::Time&/*time*/, const rclcpp::Duration&/*period*/)
{
    percent_ += 1 / duration_;
    phase = std::tanh(percent_);
    for (std::size_t i = 0; i < target_pos_.size(); i++)
    {
        ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(
            phase * target_pos_[i] + (1 - phase) * start_pos_[i]);
    }
}

void StateFixedDown::exit()
{
    percent_ = 0;
}

FSMStateName StateFixedDown::checkChange()
{
    if (percent_ < 1.5)
    {
        return FSMStateName::FIXEDDOWN;
    }
    switch (ctrl_interfaces_.control_inputs_.command)
    {
    case 1:
        return FSMStateName::PASSIVE;
    case 2:
        return allow_stand_transition_ ? FSMStateName::FIXEDSTAND : FSMStateName::FIXEDDOWN;
    default:
        return FSMStateName::FIXEDDOWN;
    }
}
