#include <algorithm>
#include <chrono>
#include <control_msgs/msg/joint_jog.hpp>
#include <controller_interface/controller_interface.hpp>
#include <controller_interface/helpers.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mutex>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "ocs2_wheel_arm_controller/DoorTask.h"
#include "ocs2_wheel_arm_controller/Interfaces.h"
#include "ocs2_wheel_arm_controller/ManualDrive.h"
#include "ocs2_wheel_arm_controller/action/open_door.hpp"
#include "ocs2_wheel_arm_controller/msg/wheel_arm_state.hpp"

namespace wheel_arm {
using namespace std::chrono_literals;
using Action = ocs2_wheel_arm_controller::action::OpenDoor;
using Goal = rclcpp_action::ServerGoalHandle<Action>;
using Snapshot = ocs2_wheel_arm_controller::msg::WheelArmState;
using Twist = geometry_msgs::msg::Twist;
using Jog = control_msgs::msg::JointJog;
using Clock = std::chrono::steady_clock;
using Callback = controller_interface::CallbackReturn;
using Configuration = controller_interface::InterfaceConfiguration;

namespace {
Configuration configuration(const std::vector<Port>& ports) {
    Configuration result{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto& p : ports) result.names.push_back(p.name());
    return result;
}

// Unknown names, duplicates and non-velocity jogs fail closed.
Arm jogVelocity(const Jog& msg) {
    Arm v = Arm::Zero();
    std::array<bool, 6> seen{};
    if (!msg.displacements.empty() || msg.joint_names.size() != msg.velocities.size() || msg.joint_names.size() > armNames.size()) return v;
    for (size_t i = 0; i < msg.joint_names.size(); ++i) {
        const auto it = std::find(armNames.begin(), armNames.end(), msg.joint_names[i]);
        const auto j = std::distance(armNames.begin(), it);
        if (it == armNames.end() || seen[j] || !std::isfinite(msg.velocities[i])) return Arm::Zero();
        seen[j] = true;
        v[j] = std::clamp(msg.velocities[i], -.45, .45);
    }
    return v;
}
}  // namespace

// Simulated time advances one step per hardware write. MPC solves synchronously
// in this isolated loop. No hardware deadlines are assumed.
class DoorController final : public controller_interface::ControllerInterface {
   public:
    Callback on_init() override { return Callback::SUCCESS; }
    Configuration command_interface_configuration() const override { return configuration(outputs_); }
    Configuration state_interface_configuration() const override { return configuration(inputs_); }

    Callback on_configure(const rclcpp_lifecycle::State&) override {
        auto node = get_node();
        telemetry_ = node->create_publisher<Snapshot>("~/state", 5);
        twist_ = node->create_subscription<Twist>("~/cmd_vel", 1, [this](const Twist& msg) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!active_ || reserved_) return;
            manual_.head<2>().setZero();
            if (std::isfinite(msg.linear.x) && std::isfinite(msg.angular.z) && msg.linear.y == 0. && msg.linear.z == 0. && msg.angular.x == 0. && msg.angular.y == 0.)
                manual_.head<2>() << std::clamp(msg.linear.x, -.25, .25), std::clamp(msg.angular.z, -.45, .45);
            baseReceived_ = Clock::now();
        });
        jog_ = node->create_subscription<Jog>("~/arm_jog", 1, [this](const Jog& msg) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!active_ || reserved_) return;
            manual_.tail<6>() = jogVelocity(msg);
            armReceived_ = Clock::now();
        });
        server_ = rclcpp_action::create_server<Action>(
            node, "~/open_door",
            [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const Action::Goal>) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!active_ || reserved_) return rclcpp_action::GoalResponse::REJECT;
                reserved_ = true;
                manual_.setZero();
                drive_.reset();
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [this](std::shared_ptr<Goal> goal) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!active_ || goal_ != goal) return rclcpp_action::CancelResponse::REJECT;
                cancel_ = true;
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](std::shared_ptr<Goal> goal) {
                std::lock_guard<std::mutex> lock(mutex_);
                goal_ = std::move(goal);
                pending_ = true;
                if (!active_) finish(false, "controller inactive");
            });
        return Callback::SUCCESS;
    }

    Callback on_activate(const rclcpp_lifecycle::State&) override {
        std::lock_guard<std::mutex> lock(mutex_);
        sensors_.clear();
        motors_.clear();
        if (!controller_interface::get_ordered_interfaces(state_interfaces_, state_interface_configuration().names, "", sensors_) ||
            !controller_interface::get_ordered_interfaces(command_interfaces_, command_interface_configuration().names, "", motors_))
            return Callback::ERROR;
        read();
        if (!valid(o_)) return Callback::ERROR;
        stop();
        write();
        phase_ = "idle";
        lastTime_ = o_.time;
        lastState_ = -1.;
        active_ = true;
        telemetry_->on_activate();
        return Callback::SUCCESS;
    }

    Callback on_deactivate(const rclcpp_lifecycle::State&) override {
        std::lock_guard<std::mutex> lock(mutex_);
        active_ = false;
        task_.cancel(o_);
        stop();
        write();
        if (goal_) finish(false, "controller deactivated");
        telemetry_->on_deactivate();
        return Callback::SUCCESS;
    }

    controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override {
        std::lock_guard<std::mutex> lock(mutex_);
        read();
        const double dt = o_.time - lastTime_;
        lastTime_ = o_.time;
        if (!valid(o_) || dt <= 0 || dt > .05) {
            task_.cancel(o_);
            stop();
            phase_ = "failed";
            if (goal_) finish(false, "invalid state or simulation clock");
        } else if (goal_) {
            updateAction();
        } else {
            const auto now = Clock::now();
            if (now - baseReceived_ > 250ms) manual_.head<2>().setZero();
            if (now - armReceived_ > 250ms) manual_.tail<6>().setZero();
            if (o_.collision > .1 || o_.force > kMaxContact) {
                stop();
                phase_ = "failed";
            } else {
                if (!manual_.isZero())
                    phase_ = "manual";
                else if (phase_ == "manual")
                    phase_ = "idle";
                command_ = integrate(o_, command_, manual_, dt);
                command_.wheels = drive_.wheels(o_.state, manual_[0], manual_[1], dt);
            }
        }
        write();
        if (o_.time - lastState_ >= .04 - 1e-8) publishState();
        return controller_interface::return_type::OK;
    }

   private:
    void read() {
        for (size_t i = 0; i < inputs_.size(); ++i) *inputs_[i].value = sensors_[i].get().get_value();
    }
    void write() {
        for (size_t i = 0; i < outputs_.size(); ++i) motors_[i].get().set_value(*outputs_[i].value);
    }
    void stop() {
        manual_.setZero();
        drive_.reset();
        command_.wheels.setZero();
        if (o_.state.tail<6>().allFinite()) command_.arm = o_.state.tail<6>().cwiseMin(upper).cwiseMax(lower);
    }

    void finish(bool success, const std::string& reason) {
        auto result = std::make_shared<Action::Result>();
        result->success = success;
        result->message = reason;
        result->door_angle = o_.door;
        if (goal_->is_canceling()) {
            result->success = false;
            goal_->canceled(result);
        } else if (success) {
            goal_->succeed(result);
        } else {
            goal_->abort(result);
        }
        goal_.reset();
        pending_ = cancel_ = reserved_ = false;
    }

    void updateAction() {
        if (cancel_ || goal_->is_canceling()) {
            task_.cancel(o_);
            stop();
            phase_ = "canceled";
            // The server enters CANCELING just after the cancel callback returns.
            if (goal_->is_canceling()) finish(false, "canceled");
            return;
        }
        if (pending_) {
            pending_ = false;
            lastFeedback_ = -1.;
            if (!task_.start(o_)) {
                stop();
                phase_ = "failed";
                finish(false, "start outside approach envelope");
                return;
            }
        }
        command_ = task_.update(o_);
        phase_ = name(task_.phase());
        if (!task_.running()) {
            finish(task_.phase() == Phase::Done, task_.reason());
        } else if (o_.time - lastFeedback_ >= .1 - 1e-8) {
            auto feedback = std::make_shared<Action::Feedback>();
            feedback->elapsed = task_.elapsed();
            feedback->phase = phase_;
            feedback->door_angle = o_.door;
            feedback->handle_angle = o_.lever;
            feedback->contact_force = o_.force;
            goal_->publish_feedback(feedback);
            lastFeedback_ = o_.time;
        }
    }

    void publishState() {
        Snapshot msg;
        msg.sim_time = o_.time;
        msg.phase = phase_;
        msg.base_xyz_rpy = {o_.state[0], o_.state[1], o_.z, o_.roll, o_.pitch, o_.state[2]};
        msg.base_speed = o_.speed;
        msg.stance_position = o_.stance;
        std::copy_n(o_.wheel.data(), wheelNames.size(), msg.wheel_position.begin());
        std::copy_n(command_.wheels.data(), wheelNames.size(), msg.wheel_command.begin());
        std::copy_n(o_.state.data() + 3, armNames.size(), msg.arm_position.begin());
        std::copy_n(command_.arm.data(), armNames.size(), msg.arm_command.begin());
        msg.door_angle = o_.door;
        msg.handle_angle = o_.lever;
        msg.contact_force = o_.force;
        msg.collision_force = o_.collision;
        telemetry_->publish(msg);
        lastState_ = o_.time;
    }

    DoorTask task_;
    ManualDrive drive_;
    Observation o_;
    Command command_;
    const std::vector<Port> inputs_{states(o_)}, outputs_{commands(command_)};
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> sensors_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> motors_;
    std::mutex mutex_;
    bool active_ = false, reserved_ = false, pending_ = false, cancel_ = false;
    double lastTime_ = 0, lastFeedback_ = 0, lastState_ = 0;
    std::string phase_ = "idle";
    Input manual_ = Input::Zero();
    Clock::time_point baseReceived_{}, armReceived_{};
    std::shared_ptr<Goal> goal_;
    rclcpp_action::Server<Action>::SharedPtr server_;
    rclcpp_lifecycle::LifecyclePublisher<Snapshot>::SharedPtr telemetry_;
    rclcpp::Subscription<Twist>::SharedPtr twist_;
    rclcpp::Subscription<Jog>::SharedPtr jog_;
};
}  // namespace wheel_arm

PLUGINLIB_EXPORT_CLASS(wheel_arm::DoorController, controller_interface::ControllerInterface)
