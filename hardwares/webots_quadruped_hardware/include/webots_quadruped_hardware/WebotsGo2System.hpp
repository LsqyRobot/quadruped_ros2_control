#ifndef WEBOTS_QUADRUPED_HARDWARE__WEBOTS_GO2_SYSTEM_HPP_
#define WEBOTS_QUADRUPED_HARDWARE__WEBOTS_GO2_SYSTEM_HPP_

#include <webots/types.h>

#include <array>
#include <string>
#include <unordered_map>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "webots_ros2_control/Ros2ControlSystemInterface.hpp"

namespace webots_quadruped_hardware {

class WebotsGo2System final : public webots_ros2_control::Ros2ControlSystemInterface {
   public:
    WebotsGo2System() = default;

    // Called by webots_ros2_control::Ros2Control before the ResourceManager imports
    // this component. It runs inside the Webots controller process, so the Webots C
    // API is available here.
    void init(webots_ros2_driver::WebotsNode* node, const hardware_interface::HardwareInfo& info) override;

    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
    hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

   private:
    struct Joint {
        std::string name;
        WbDeviceTag motor = 0;
        WbDeviceTag sensor = 0;
        double position = 0.0;
        double velocity = 0.0;
        double effort = 0.0;
        double position_command = 0.0;
        double velocity_command = 0.0;
        double effort_command = 0.0;
        double kp = 0.0;
        double kd = 0.0;
        double max_torque = 0.0;
    };

    static int imuFieldIndex(const std::string& interface_name);
    static int odometerFieldIndex(const std::string& interface_name);
    int imuStateCount() const;
    void updateImuStates();
    void updateOdometerStates(double dt);

    std::vector<Joint> joints_;
    std::vector<double> previous_positions_;
    double last_read_time_ = 0.0;
    bool has_previous_read_ = false;
    std::unordered_map<std::string, int> sensor_interface_to_index_;

    WbDeviceTag inertial_unit_ = 0;
    WbDeviceTag gyro_ = 0;
    WbDeviceTag accelerometer_ = 0;
    bool has_imu_ = false;
    std::string imu_sensor_name_ = "imu_sensor";
    std::array<double, 10> imu_states_{};
    int basic_time_step_ms_ = 16;

    // Base odometry from a Webots GPS device on the trunk (position.x/y/z and
    // velocity.x/y/z state interfaces, same names as the MuJoCo odometer).
    std::unordered_map<std::string, int> odometer_interface_to_index_;
    WbDeviceTag gps_ = 0;
    bool has_odometer_ = false;
    std::string odometer_sensor_name_ = "odometer";
    std::array<double, 6> odometer_states_{};
    std::array<double, 3> previous_odometer_position_{};
    double last_odometer_log_time_ = -1.0;
};

}  // namespace webots_quadruped_hardware

#endif  // WEBOTS_QUADRUPED_HARDWARE__WEBOTS_GO2_SYSTEM_HPP_
