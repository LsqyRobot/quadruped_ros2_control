#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

#include "ocs2_wheel_arm_controller/Interfaces.h"
#include "ocs2_wheel_arm_controller/Simulation.h"

namespace wheel_arm {
class MujocoSystem final : public hardware_interface::SystemInterface {
   public:
    using Callback = hardware_interface::CallbackReturn;
    using Status = hardware_interface::return_type;

    Callback on_init(const hardware_interface::HardwareInfo& info) override {
        if (SystemInterface::on_init(info) != Callback::SUCCESS) return Callback::ERROR;
        try {
            simulation_ = std::make_unique<Simulation>(info.hardware_parameters.at("scene_path"));
            observation_ = simulation_->read();
            command_.arm = observation_.state.tail<6>();
            return Callback::SUCCESS;
        } catch (const std::exception& error) {
            RCLCPP_ERROR(rclcpp::get_logger("wheel_arm_sim"), "Cannot initialize door scene: %s", error.what());
            return Callback::ERROR;
        }
    }

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
        std::vector<hardware_interface::StateInterface> result;
        for (const auto& p : states(observation_)) result.emplace_back(p.prefix, p.type, p.value);
        return result;
    }

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
        std::vector<hardware_interface::CommandInterface> result;
        for (const auto& p : commands(command_)) result.emplace_back(p.prefix, p.type, p.value);
        return result;
    }

    Status read(const rclcpp::Time&, const rclcpp::Duration&) override {
        simulation_->read(observation_);  // retain the addresses of the exported state values
        return Status::OK;
    }

    Status write(const rclcpp::Time&, const rclcpp::Duration&) override {
        try {
            simulation_->step(command_);
            return Status::OK;
        } catch (const std::exception& error) {
            RCLCPP_ERROR(rclcpp::get_logger("wheel_arm_sim"), "Simulation stopped: %s", error.what());
            return Status::ERROR;
        }
    }

   private:
    std::unique_ptr<Simulation> simulation_;
    Observation observation_;
    Command command_;
};
}  // namespace wheel_arm

PLUGINLIB_EXPORT_CLASS(wheel_arm::MujocoSystem, hardware_interface::SystemInterface)
