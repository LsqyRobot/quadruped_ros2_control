#include "webots_quadruped_hardware/WebotsGo2System.hpp"

#include <webots/accelerometer.h>
#include <webots/device.h>
#include <webots/gps.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>

#include <algorithm>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace webots_quadruped_hardware {

namespace {
WbDeviceTag requireDevice(const std::string& name, WbNodeType expected_type, const char* what) {
    const WbDeviceTag tag = wb_robot_get_device(name.c_str());
    if (tag == 0 || wb_device_get_node_type(tag) != expected_type) {
        throw std::runtime_error("WebotsGo2System: " + std::string(what) + " device '" + name + "' was not found in the Webots robot");
    }
    return tag;
}
}  // namespace

int WebotsGo2System::odometerFieldIndex(const std::string& interface_name) {
    static const std::unordered_map<std::string, int> kFields = {
        {"position.x", 0}, {"position.y", 1}, {"position.z", 2}, {"velocity.x", 3}, {"velocity.y", 4}, {"velocity.z", 5},
    };
    const auto it = kFields.find(interface_name);
    return it == kFields.end() ? -1 : it->second;
}

int WebotsGo2System::imuFieldIndex(const std::string& interface_name) {
    static const std::unordered_map<std::string, int> kFields = {
        {"orientation.w", 0},      {"orientation.x", 1},      {"orientation.y", 2},         {"orientation.z", 3},         {"angular_velocity.x", 4},
        {"angular_velocity.y", 5}, {"angular_velocity.z", 6}, {"linear_acceleration.x", 7}, {"linear_acceleration.y", 8}, {"linear_acceleration.z", 9},
    };
    const auto it = kFields.find(interface_name);
    return it == kFields.end() ? -1 : it->second;
}

void WebotsGo2System::init(webots_ros2_driver::WebotsNode* /*node*/, const hardware_interface::HardwareInfo& info) {
    joints_.clear();
    previous_positions_.clear();
    sensor_interface_to_index_.clear();
    odometer_interface_to_index_.clear();
    gps_ = 0;
    has_odometer_ = false;
    last_odometer_log_time_ = -1.0;
    has_previous_read_ = false;
    basic_time_step_ms_ = static_cast<int>(wb_robot_get_basic_time_step());
    if (basic_time_step_ms_ <= 0) {
        basic_time_step_ms_ = 16;
    }

    if (info.joints.empty()) {
        throw std::runtime_error("WebotsGo2System: no joints found in <ros2_control>");
    }

    for (const auto& joint_info : info.joints) {
        Joint joint;
        joint.name = joint_info.name;

        const WbDeviceTag device = wb_robot_get_device(joint.name.c_str());
        if (device != 0) {
            const WbNodeType type = wb_device_get_node_type(device);
            if (type == WB_NODE_ROTATIONAL_MOTOR || type == WB_NODE_LINEAR_MOTOR) {
                joint.motor = device;
            }
        }
        if (joint.motor != 0) {
            joint.sensor = wb_motor_get_position_sensor(joint.motor);
        }
        if (joint.sensor == 0) {
            const WbDeviceTag sensor = wb_robot_get_device((joint.name + "_sensor").c_str());
            if (sensor != 0 && wb_device_get_node_type(sensor) == WB_NODE_POSITION_SENSOR) {
                joint.sensor = sensor;
                joint.motor = wb_position_sensor_get_motor(sensor);
            }
        }
        if (joint.motor == 0 || joint.sensor == 0) {
            throw std::runtime_error("WebotsGo2System: cannot find a motor + position sensor for joint '" + joint.name + "'");
        }

        wb_position_sensor_enable(joint.sensor, basic_time_step_ms_);
        wb_motor_enable_torque_feedback(joint.motor, basic_time_step_ms_);
        joint.position = wb_position_sensor_get_value(joint.sensor);
        if (!std::isfinite(joint.position)) {
            joint.position = 0.0;
        }

        // Hold the initial pose by a light torque PD until a controller claims and
        // rewrites the command handles. This avoids dropping the robot while
        // controller_manager/spawner start up. Controllers overwrite these every cycle.
        joint.max_torque = wb_motor_get_max_torque(joint.motor);
        joint.position_command = joint.position;
        joint.velocity_command = 0.0;
        joint.effort_command = 0.0;
        joint.kp = 40.0;
        joint.kd = 2.0;
        joints_.push_back(joint);
        previous_positions_.push_back(joint.position);
    }

    // IMU: Webots has no single IMU device; compose InertialUnit + Gyro + Accelerometer.
    // Odometer: a Webots GPS device on the trunk provides world-frame base position;
    // velocity is derived by finite differences (same contract as the MuJoCo odometer).
    for (const auto& sensor_info : info.sensors) {
        bool is_imu = sensor_info.name == "imu_sensor";
        bool is_odometer = sensor_info.name == "odometer";
        for (const auto& interface_info : sensor_info.state_interfaces) {
            if (!is_imu && imuFieldIndex(interface_info.name) >= 0) {
                is_imu = true;
            }
            if (!is_odometer && odometerFieldIndex(interface_info.name) >= 0) {
                is_odometer = true;
            }
        }
        if (is_odometer) {
            odometer_sensor_name_ = sensor_info.name;
            odometer_interface_to_index_.clear();
            for (const auto& interface_info : sensor_info.state_interfaces) {
                const int index = odometerFieldIndex(interface_info.name);
                if (index < 0) {
                    throw std::runtime_error("WebotsGo2System: unsupported odometer interface '" + sensor_info.name + "/" + interface_info.name + "'");
                }
                odometer_interface_to_index_[interface_info.name] = index;
            }
            if (!odometer_interface_to_index_.empty()) {
                gps_ = requireDevice("odometer", WB_NODE_GPS, "GPS");
                wb_gps_enable(gps_, basic_time_step_ms_);
                has_odometer_ = true;
                updateOdometerStates(0.0);
            }
            continue;
        }
        if (!is_imu) {
            continue;
        }
        imu_sensor_name_ = sensor_info.name;
        sensor_interface_to_index_.clear();
        for (const auto& interface_info : sensor_info.state_interfaces) {
            const int index = imuFieldIndex(interface_info.name);
            if (index < 0) {
                throw std::runtime_error("WebotsGo2System: unsupported IMU interface '" + sensor_info.name + "/" + interface_info.name + "'");
            }
            sensor_interface_to_index_[interface_info.name] = index;
        }
        if (!sensor_interface_to_index_.empty()) {
            inertial_unit_ = requireDevice("imu_inertial", WB_NODE_INERTIAL_UNIT, "InertialUnit");
            gyro_ = requireDevice("imu_gyro", WB_NODE_GYRO, "Gyro");
            accelerometer_ = requireDevice("imu_accel", WB_NODE_ACCELEROMETER, "Accelerometer");
            wb_inertial_unit_enable(inertial_unit_, basic_time_step_ms_);
            wb_gyro_enable(gyro_, basic_time_step_ms_);
            wb_accelerometer_enable(accelerometer_, basic_time_step_ms_);
            has_imu_ = true;
            updateImuStates();
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("webots_quadruped_hardware"), "WebotsGo2System initialized: %zu joints, imu=%s, odometer=%s, basicTimeStep=%d ms", joints_.size(), has_imu_ ? "yes" : "no",
                has_odometer_ ? "yes" : "no", basic_time_step_ms_);
}

void WebotsGo2System::updateOdometerStates(const double dt) {
    if (!has_odometer_) {
        return;
    }
    const double* position = wb_gps_get_values(gps_);  // world frame, metres
    for (int i = 0; i < 3; ++i) {
        if (std::isfinite(position[i])) {
            odometer_states_[i] = position[i];
        }
        odometer_states_[3 + i] = dt > 1e-9 ? (odometer_states_[i] - previous_odometer_position_[i]) / dt : 0.0;
        previous_odometer_position_[i] = odometer_states_[i];
    }
    // Optional debug trace (launch with odometer_log:=true -> --log-level ...:=debug)
    // so motion can be checked without adding a dedicated odometry broadcaster.
    const double now = wb_robot_get_time();
    if (now - last_odometer_log_time_ >= 1.0) {
        last_odometer_log_time_ = now;
        RCLCPP_DEBUG(rclcpp::get_logger("webots_quadruped_hardware"), "odometer: position=(%.3f, %.3f, %.3f) velocity=(%.3f, %.3f, %.3f)", odometer_states_[0], odometer_states_[1],
                     odometer_states_[2], odometer_states_[3], odometer_states_[4], odometer_states_[5]);
    }
}

void WebotsGo2System::updateImuStates() {
    if (!has_imu_) {
        return;
    }
    const double* quaternion = wb_inertial_unit_get_quaternion(inertial_unit_);  // x, y, z, w
    imu_states_[0] = quaternion[3];                                              // orientation.w
    imu_states_[1] = quaternion[0];                                              // orientation.x
    imu_states_[2] = quaternion[1];                                              // orientation.y
    imu_states_[3] = quaternion[2];                                              // orientation.z

    const double* angular_velocity = wb_gyro_get_values(gyro_);
    imu_states_[4] = angular_velocity[0];
    imu_states_[5] = angular_velocity[1];
    imu_states_[6] = angular_velocity[2];

    const double* linear_acceleration = wb_accelerometer_get_values(accelerometer_);
    imu_states_[7] = linear_acceleration[0];
    imu_states_[8] = linear_acceleration[1];
    imu_states_[9] = linear_acceleration[2];
}

hardware_interface::CallbackReturn WebotsGo2System::on_init(const hardware_interface::HardwareInfo& info) { return webots_ros2_control::Ros2ControlSystemInterface::on_init(info); }

hardware_interface::CallbackReturn WebotsGo2System::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
    has_previous_read_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn WebotsGo2System::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
    for (auto& joint : joints_) {
        if (joint.motor != 0) {
            wb_motor_set_torque(joint.motor, 0.0);
        }
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> WebotsGo2System::export_state_interfaces() {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (auto& joint : joints_) {
        interfaces.emplace_back(joint.name, hardware_interface::HW_IF_POSITION, &joint.position);
        interfaces.emplace_back(joint.name, hardware_interface::HW_IF_VELOCITY, &joint.velocity);
        interfaces.emplace_back(joint.name, hardware_interface::HW_IF_EFFORT, &joint.effort);
    }
    for (const auto& [interface_name, index] : sensor_interface_to_index_) {
        interfaces.emplace_back(imu_sensor_name_, interface_name, &imu_states_[index]);
    }
    for (const auto& [interface_name, index] : odometer_interface_to_index_) {
        interfaces.emplace_back(odometer_sensor_name_, interface_name, &odometer_states_[index]);
    }
    return interfaces;
}

std::vector<hardware_interface::CommandInterface> WebotsGo2System::export_command_interfaces() {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (auto& joint : joints_) {
        interfaces.emplace_back(joint.name, hardware_interface::HW_IF_POSITION, &joint.position_command);
        interfaces.emplace_back(joint.name, hardware_interface::HW_IF_VELOCITY, &joint.velocity_command);
        interfaces.emplace_back(joint.name, hardware_interface::HW_IF_EFFORT, &joint.effort_command);
        interfaces.emplace_back(joint.name, "kp", &joint.kp);
        interfaces.emplace_back(joint.name, "kd", &joint.kd);
    }
    return interfaces;
}

hardware_interface::return_type WebotsGo2System::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    const double now = wb_robot_get_time();
    const double dt = has_previous_read_ ? (now - last_read_time_) : 0.0;

    for (size_t i = 0; i < joints_.size(); ++i) {
        auto& joint = joints_[i];
        const double position = wb_position_sensor_get_value(joint.sensor);
        joint.position = std::isfinite(position) ? position : joint.position;
        if (has_previous_read_ && dt > 1e-9) {
            joint.velocity = (joint.position - previous_positions_[i]) / dt;
        } else {
            joint.velocity = 0.0;
        }
        previous_positions_[i] = joint.position;

        const double torque = wb_motor_get_torque_feedback(joint.motor);
        if (std::isfinite(torque)) {
            joint.effort = torque;
        }
    }
    last_read_time_ = now;
    has_previous_read_ = true;

    if (has_imu_) {
        updateImuStates();
    }
    if (has_odometer_) {
        updateOdometerStates(dt);
    }
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type WebotsGo2System::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    for (auto& joint : joints_) {
        if (joint.motor == 0) {
            continue;
        }
        const double q_des = std::isfinite(joint.position_command) ? joint.position_command : joint.position;
        const double dq_des = std::isfinite(joint.velocity_command) ? joint.velocity_command : 0.0;
        const double tau_ff = std::isfinite(joint.effort_command) ? joint.effort_command : 0.0;
        const double kp = std::isfinite(joint.kp) ? joint.kp : 0.0;
        const double kd = std::isfinite(joint.kd) ? joint.kd : 0.0;
        double torque = tau_ff + kp * (q_des - joint.position) + kd * (dq_des - joint.velocity);
        if (!std::isfinite(torque)) {
            torque = 0.0;
        }
        if (joint.max_torque > 0.0) {
            torque = std::clamp(torque, -joint.max_torque, joint.max_torque);
        }
        wb_motor_set_torque(joint.motor, torque);
    }
    return hardware_interface::return_type::OK;
}

}  // namespace webots_quadruped_hardware

PLUGINLIB_EXPORT_CLASS(webots_quadruped_hardware::WebotsGo2System, webots_ros2_control::Ros2ControlSystemInterface)
