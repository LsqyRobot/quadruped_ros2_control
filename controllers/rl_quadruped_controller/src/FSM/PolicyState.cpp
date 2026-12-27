//
// v0.0.3: RL state with a 500 Hz proprioceptive observation queue, a locked
// 50 Hz sampler and a backend-agnostic 50 Hz inference worker.
// v0.0.4: the active policy/model snapshot comes from RLModelManager. Model
// manifests may use a different joint order than robot_control.yaml's `joints`;
// PolicyModelConfig adapts observations and targets in both directions.
//

#include "rl_quadruped_controller/FSM/PolicyState.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <rclcpp/logging.hpp>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace {
/**
 * Rotate a vector by the inverse of a unit quaternion (w, x, y, z).
 *
 * This is the same expression used by the original Torch-based implementation
 * (a - b + c with a = v(2*w^2-1), b = 2*w*(q_vec x v), c = 2*q_vec*(q_vec.v)).
 */
std::array<float, 3> rotateVectorInverse(const std::array<float, 4>& q_wxyz, const std::array<float, 3>& v) {
    const float w = q_wxyz[0];
    const float x = q_wxyz[1];
    const float y = q_wxyz[2];
    const float z = q_wxyz[3];

    const float dot = x * v[0] + y * v[1] + z * v[2];
    const float cx = y * v[2] - z * v[1];
    const float cy = z * v[0] - x * v[2];
    const float cz = x * v[1] - y * v[0];
    const float a_scale = 2.0f * w * w - 1.0f;
    const float b_scale = 2.0f * w;
    const float c_scale = 2.0f * dot;

    return {
        v[0] * a_scale - cx * b_scale + x * c_scale,
        v[1] * a_scale - cy * b_scale + y * c_scale,
        v[2] * a_scale - cz * b_scale + z * c_scale,
    };
}

float clampValue(const float value, const float low, const float high) { return std::max(low, std::min(high, value)); }

std::string toLower(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}
}  // namespace

PolicyState::PolicyState(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component, FSMStateName state_name, std::string state_name_string, std::string policy_slot,
                         rl_quadruped_controller::PolicyTransition transition)
    : FSMState(state_name, std::move(state_name_string), ctrl_interfaces), node_(ctrl_component.node_), policy_slot_(std::move(policy_slot)), transition_(transition) {
    if (!node_) {
        throw std::runtime_error("PolicyState: CtrlComponent::node_ is null");
    }
    if (!ctrl_component.model_manager_) {
        throw std::runtime_error("PolicyState: CtrlComponent::model_manager_ is null");
    }

    auto get_or_declare = [this](const std::string& name, auto default_value) {
        using T = decltype(default_value);
        if (node_->has_parameter(name)) {
            return node_->get_parameter(name).get_value<T>();
        }
        return node_->declare_parameter<T>(name, default_value);
    };
    auto get_numeric_parameter = [this](const std::string& name, double default_value) {
        if (!node_->has_parameter(name)) {
            return node_->declare_parameter<double>(name, default_value);
        }
        const auto& parameter = node_->get_parameter(name);
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
            return static_cast<double>(parameter.as_int());
        }
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            return parameter.as_double();
        }
        throw std::runtime_error("PolicyState: parameter '" + name + "' must be numeric");
    };

    use_rl_thread_ = get_or_declare(std::string("use_rl_thread"), use_rl_thread_);
    observation_rate_hz_ = get_numeric_parameter("observation_rate_hz", observation_rate_hz_);
    inference_rate_hz_ = get_numeric_parameter("inference_rate_hz", inference_rate_hz_);
    observation_queue_size_ = static_cast<std::size_t>(get_or_declare(std::string("observation_queue_size"), static_cast<int>(observation_queue_size_)));

    if (observation_rate_hz_ <= 0.0) {
        throw std::runtime_error("PolicyState: observation_rate_hz must be positive");
    }
    if (inference_rate_hz_ <= 0.0) {
        throw std::runtime_error("PolicyState: inference_rate_hz must be positive");
    }
    if (observation_queue_size_ == 0) {
        throw std::runtime_error("PolicyState: observation_queue_size must be positive");
    }

    observation_ = std::make_unique<rl_quadruped_controller::ProprioceptiveObservation>(observation_rate_hz_, observation_queue_size_);
    inference_queue_ = std::make_unique<rl_quadruped_controller::ObservationQueue<rl_quadruped_controller::ProprioceptiveFrame>>(observation_queue_size_);

    // FSM-level policy binding: this state owns its `policy_slot` from
    // robot_control.yaml's policy_models, loaded eagerly at controller init.
    configureForModel(ctrl_component.model_manager_->modelForSlot(policy_slot_));
    if (transition_ != rl_quadruped_controller::PolicyTransition::RL) {
        // ~1.8 s minimum phase time:
        //  - DOWN: legacy FIXEDDOWN dwell before accepting FSM commands;
        //  - STAND_UP: minimum stand-up phase before the stand_up -> locomotion
        //    handoff is allowed.  The handoff still needs the stability gate to
        //    hold for stand_complete_hold_seconds; this minimum avoids handing
        //    over during the initial fast rise.  There is no FIXEDSTAND state.
        min_dwell_ticks_ = static_cast<std::size_t>(std::lround(1.8 * static_cast<double>(ctrl_interfaces_.frequency_)));
    }

    RCLCPP_INFO(node_->get_logger(),
                "Policy observation pipeline configured (slot='%s'): observation_rate=%.1f Hz, "
                "inference_rate=%.1f Hz, queue_size=%zu, controller_update_rate=%d Hz",
                policy_slot_.c_str(), observation_rate_hz_, inference_rate_hz_, observation_queue_size_, ctrl_interfaces_.frequency_);
    const double controller_rate = static_cast<double>(ctrl_interfaces_.frequency_);
    if (observation_rate_hz_ > controller_rate + 0.5) {
        RCLCPP_WARN(node_->get_logger(),
                    "observation_rate_hz (%.1f) exceeds controller update_rate (%.1f Hz); actual "
                    "observation updates are capped by the controller/controller_manager tick",
                    observation_rate_hz_, controller_rate);
    } else if (std::abs(observation_rate_hz_ - controller_rate) > 0.5) {
        RCLCPP_INFO(node_->get_logger(),
                    "Observation updates will be rate-limited to %.1f Hz while the controller ticks at "
                    "%.1f Hz",
                    observation_rate_hz_, controller_rate);
    }
}

PolicyState::~PolicyState() { stopWorkers(); }

void PolicyState::configureForModel(const std::shared_ptr<const rl_quadruped_controller::LoadedPolicyModel>& model) {
    if (!model || !model->backend) {
        throw std::runtime_error("PolicyState: cannot configure a null/incomplete policy model");
    }
    active_model_ = model;
    const auto& config = active_model_->config;

    num_dofs_ = static_cast<std::size_t>(config.num_of_dofs);
    if (num_dofs_ == 0 ||
        ctrl_interfaces_.joint_position_state_interface_.size() != num_dofs_ ||
        ctrl_interfaces_.joint_velocity_state_interface_.size() != num_dofs_ ||
        ctrl_interfaces_.joint_effort_state_interface_.size() != num_dofs_ ||
        ctrl_interfaces_.joint_position_command_interface_.size() != num_dofs_ ||
        ctrl_interfaces_.joint_velocity_command_interface_.size() != num_dofs_ ||
        ctrl_interfaces_.joint_torque_command_interface_.size() != num_dofs_ ||
        ctrl_interfaces_.joint_kp_command_interface_.size() != num_dofs_ ||
        ctrl_interfaces_.joint_kd_command_interface_.size() != num_dofs_) {
        throw std::runtime_error("PolicyState: model '" + config.id + "' declares " + std::to_string(num_dofs_) +
                                 " joints, but the controller's command/state interface counts differ (state pos=" +
                                 std::to_string(ctrl_interfaces_.joint_position_state_interface_.size()) +
                                 ", command pos=" + std::to_string(ctrl_interfaces_.joint_position_command_interface_.size()) + ")");
    }

    history_.reset();
    if (!config.observations_history.empty()) {
        history_ = std::make_unique<rl_quadruped_controller::ObservationHistory>(static_cast<std::size_t>(config.num_observations), config.observations_history.size());
    }
    capture_frame_.joint_position.assign(num_dofs_, 0.0f);
    capture_frame_.joint_velocity.assign(num_dofs_, 0.0f);
    capture_frame_.last_action.assign(num_dofs_, 0.0f);
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        last_action_.assign(num_dofs_, 0.0f);
        action_ema_position_robot_.assign(num_dofs_, 0.0f);
    }
    resetCommandState();

    RCLCPP_INFO(node_->get_logger(), "Loaded policy model '%s' (%zu inputs, %zu outputs) with backend '%s' (slot '%s')", active_model_->model_file.c_str(), active_model_->backend->inputNames().size(),
                active_model_->backend->outputNames().size(), active_model_->backend_name.c_str(), policy_slot_.c_str());

    std::ostringstream joint_order;
    for (std::size_t i = 0; i < config.joint_order.size(); ++i) {
        if (i != 0) {
            joint_order << ", ";
        }
        joint_order << config.joint_order[i];
    }
    RCLCPP_INFO(node_->get_logger(),
                "Policy model active (slot='%s'): id='%s', backend='%s', file='%s', input='%s', "
                "output='%s', obs=%d, history_steps=%zu, input_width=%zu, joint_order=[%s]",
                policy_slot_.c_str(), config.id.c_str(), active_model_->backend_name.c_str(), active_model_->model_file.c_str(), config.input_name.c_str(), config.output_name.c_str(),
                config.num_observations, config.historySteps(), config.modelInputSize(), joint_order.str().c_str());
}

void PolicyState::enter() {
    dwell_ticks_ = 0;
    upright_ticks_ = 0;
    action_ema_initialized_ = false;
    enter_time_ = Clock::now();
    stats_time_ = enter_time_;
    observation_sequence_ = 0;
    observation_updates_.store(0);
    sampled_frames_.store(0);
    inference_runs_.store(0);
    last_stats_updates_ = 0;
    last_stats_samples_ = 0;
    last_stats_inferences_ = 0;

    observation_->reset();
    inference_queue_->clear();
    if (history_) {
        history_->clear();
    }
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        std::fill(last_action_.begin(), last_action_.end(), 0.0f);
    }
    resetCommandState();
    if (active_model_ && active_model_->config.action_ema_alpha < 1.0 && num_dofs_ > 0 &&
        ctrl_interfaces_.joint_position_state_interface_.size() >= num_dofs_) {
        // SmoothJointPositionAction initializes its filter from current joint
        // positions on the first step after reset. Do the same here so the first
        // getup command does not snap the robot toward the default pose.
        const auto& joint_pos = ctrl_interfaces_.joint_position_state_interface_;
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (std::size_t r = 0; r < num_dofs_; ++r) {
            command_.position[r] = joint_pos[r].get().get_value();
        }
    }
    if (transition_ == rl_quadruped_controller::PolicyTransition::DOWN) {
        // Legacy FixedDown clear: holding command 2 must not bounce down -> stand
        // immediately after the dwell; the user re-issues command 2 to go to stand.
        ctrl_interfaces_.control_inputs_.command = 0;
    }

    running_.store(true);
    next_sync_tick_ = Clock::now();
    next_observation_tick_ = Clock::now();
    if (use_rl_thread_) {
        startWorkers();
    }
    RCLCPP_INFO(node_->get_logger(),
                "Policy observation pipeline started (slot='%s'): %s, target update %.1f Hz, "
                "sample/inference %.1f Hz, queue %zu frames",
                policy_slot_.c_str(), use_rl_thread_ ? "threaded" : "synchronous", observation_rate_hz_, inference_rate_hz_, observation_queue_size_);
}

void PolicyState::run(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
    if (!running_.load() || !observation_) {
        return;
    }

    if (transition_ != rl_quadruped_controller::PolicyTransition::RL && dwell_ticks_ < min_dwell_ticks_) {
        ++dwell_ticks_;
    }

    if (transition_ == rl_quadruped_controller::PolicyTransition::STAND_UP && active_model_ && active_model_->config.auto_stand_to_rl) {
        const auto& imu = ctrl_interfaces_.imu_state_interface_;
        const auto& joint_pos = ctrl_interfaces_.joint_position_state_interface_;
        if (imu.size() >= 4 && joint_pos.size() >= num_dofs_) {
            std::array<float, 4> quaternion{};
            for (std::size_t i = 0; i < quaternion.size(); ++i) {
                quaternion[i] = static_cast<float>(imu[i].get().get_value());
            }
            const auto gravity = rotateVectorInverse(quaternion, {0.0f, 0.0f, -1.0f});
            const auto default_pos = active_model_->config.defaultPositionRobotOrder();
            float joint_error = 0.0f;
            for (std::size_t r = 0; r < num_dofs_; ++r) {
                joint_error += std::abs(static_cast<float>(joint_pos[r].get().get_value()) - default_pos[r]);
            }
            joint_error /= static_cast<float>(num_dofs_);
            last_stand_gravity_z_ = gravity[2];
            last_stand_joint_error_ = joint_error;
            const bool upright =
                gravity[2] <= static_cast<float>(active_model_->config.stand_complete_gravity_z) && joint_error <= static_cast<float>(active_model_->config.stand_complete_joint_error);
            if (upright) {
                ++upright_ticks_;
            } else {
                upright_ticks_ = 0;
            }
        }
    }

    const auto now = Clock::now();
    bool capture_observation = true;
    if (observation_rate_hz_ + 0.5 < static_cast<double>(ctrl_interfaces_.frequency_)) {
        if (now < next_observation_tick_) {
            capture_observation = false;
        } else {
            const auto observation_period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / observation_rate_hz_));
            next_observation_tick_ = now + observation_period;
        }
    }

    if (capture_observation) {
        captureProprioceptiveFrame(capture_frame_);
        observation_->update(capture_frame_);
        observation_updates_.fetch_add(1);
    }

    if (!use_rl_thread_) {
        runSynchronousInference();
    }
    setCommand();
    maybeLogStats(now);
}

void PolicyState::exit() {
    stopWorkers();
    running_.store(false);
    if (observation_) {
        observation_->reset();
    }
    if (inference_queue_) {
        inference_queue_->clear();
    }
    if (history_) {
        history_->clear();
    }
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        std::fill(last_action_.begin(), last_action_.end(), 0.0f);
    }
}

FSMStateName PolicyState::checkChange() {
    if (transition_ == rl_quadruped_controller::PolicyTransition::DOWN && dwell_ticks_ < min_dwell_ticks_) {
        return state_name;
    }
    if (transition_ == rl_quadruped_controller::PolicyTransition::STAND_UP) {
        // Internal RL phase: StateRL owns FSM transitions and decides when the
        // stand_up -> locomotion phase switch happens (see standGateStatus()).
        return state_name;
    }
    return rl_quadruped_controller::policyCommandTarget(transition_, ctrl_interfaces_.control_inputs_.command);
}

PolicyState::StandGateStatus PolicyState::standGateStatus() const {
    StandGateStatus status;
    status.enabled = transition_ == rl_quadruped_controller::PolicyTransition::STAND_UP && active_model_ && active_model_->config.auto_stand_to_rl;
    status.gravity_z = last_stand_gravity_z_;
    status.joint_error = last_stand_joint_error_;
    if (status.enabled) {
        const auto hold_ticks = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(active_model_->config.stand_complete_hold_seconds * static_cast<double>(ctrl_interfaces_.frequency_))));
        status.satisfied = dwell_ticks_ >= min_dwell_ticks_ && upright_ticks_ >= hold_ticks;
    }
    return status;
}

void PolicyState::startWorkers() {
    if (!use_rl_thread_ || sampler_thread_.joinable() || inference_thread_.joinable()) {
        return;
    }
    sampler_thread_ = std::thread(&PolicyState::samplerLoop, this);
    inference_thread_ = std::thread(&PolicyState::inferenceLoop, this);
}

void PolicyState::stopWorkers() {
    running_.store(false);
    worker_cv_.notify_all();
    if (sampler_thread_.joinable()) {
        sampler_thread_.join();
    }
    if (inference_thread_.joinable()) {
        inference_thread_.join();
    }
}

void PolicyState::samplerLoop() {
    const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / inference_rate_hz_));
    auto next_tick = Clock::now() + period;
    while (running_.load()) {
        std::unique_lock<std::mutex> lock(worker_mutex_);
        worker_cv_.wait_until(lock, next_tick, [this] { return !running_.load(); });
        if (!running_.load()) {
            break;
        }
        lock.unlock();

        rl_quadruped_controller::ProprioceptiveFrame frame;
        if (observation_ && observation_->latest(frame)) {
            inference_queue_->push(frame);
            sampled_frames_.fetch_add(1);
            worker_cv_.notify_all();
        }

        next_tick += period;
        const auto now = Clock::now();
        if (next_tick < now - period) {
            next_tick = now + period;
        }
    }
}

void PolicyState::inferenceLoop() {
    while (running_.load()) {
        rl_quadruped_controller::ProprioceptiveFrame frame;
        {
            std::unique_lock<std::mutex> lock(worker_mutex_);
            worker_cv_.wait_for(lock, std::chrono::milliseconds(100), [this] { return !running_.load() || (inference_queue_ && !inference_queue_->empty()); });
            if (!running_.load()) {
                break;
            }
        }
        if (!inference_queue_ || !inference_queue_->popLatest(frame)) {
            continue;
        }
        try {
            inferOnce(frame);
            inference_runs_.fetch_add(1);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node_->get_logger(), "Policy inference failed (slot '%s'): %s", policy_slot_.c_str(), e.what());
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}

void PolicyState::runSynchronousInference() {
    const auto now = Clock::now();
    if (now < next_sync_tick_) {
        return;
    }
    const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / inference_rate_hz_));
    next_sync_tick_ = now + period;

    rl_quadruped_controller::ProprioceptiveFrame frame;
    if (!observation_ || !observation_->latest(frame)) {
        return;
    }
    inference_queue_->push(frame);
    sampled_frames_.fetch_add(1);

    rl_quadruped_controller::ProprioceptiveFrame sampled;
    if (inference_queue_->popLatest(sampled)) {
        try {
            inferOnce(sampled);
            inference_runs_.fetch_add(1);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node_->get_logger(), "Policy inference failed (slot '%s'): %s", policy_slot_.c_str(), e.what());
        }
    }
}

void PolicyState::maybeLogStats(const Clock::time_point now) {
    const double elapsed = std::chrono::duration<double>(now - stats_time_).count();
    if (elapsed < 2.0) {
        return;
    }
    const auto updates = observation_updates_.load();
    const auto samples = sampled_frames_.load();
    const auto inferences = inference_runs_.load();
    RCLCPP_INFO(node_->get_logger(),
                "Policy observation pipeline stats (slot='%s'): updates=%.1f Hz, sampled=%.1f Hz, "
                "inference=%.1f Hz, obs_queue=%zu/%zu, sampled_queue=%zu/%zu, obs_updates=%llu, "
                "obs_dropped=%llu, inference_runs=%llu, backend=%s",
                policy_slot_.c_str(), static_cast<double>(updates - last_stats_updates_) / elapsed, static_cast<double>(samples - last_stats_samples_) / elapsed,
                static_cast<double>(inferences - last_stats_inferences_) / elapsed, observation_ ? observation_->size() : 0, observation_ ? observation_->queueCapacity() : 0,
                inference_queue_ ? inference_queue_->size() : 0, inference_queue_ ? inference_queue_->capacity() : 0, static_cast<unsigned long long>(updates),
                static_cast<unsigned long long>(observation_ ? observation_->droppedCount() : 0), static_cast<unsigned long long>(inferences),
                active_model_ ? active_model_->backend_name.c_str() : "?");

    stats_time_ = now;
    last_stats_updates_ = updates;
    last_stats_samples_ = samples;
    last_stats_inferences_ = inferences;
}

void PolicyState::captureProprioceptiveFrame(rl_quadruped_controller::ProprioceptiveFrame& frame) {
    frame.stamp = Clock::now();
    frame.sequence = observation_sequence_++;

    const auto& imu = ctrl_interfaces_.imu_state_interface_;
    const auto& joint_pos = ctrl_interfaces_.joint_position_state_interface_;
    const auto& joint_vel = ctrl_interfaces_.joint_velocity_state_interface_;
    if (imu.size() < 10 || num_dofs_ == 0 || joint_pos.size() < num_dofs_ || joint_vel.size() < num_dofs_) {
        return;
    }

    for (std::size_t i = 0; i < 4; ++i) {
        frame.quaternion_wxyz[i] = static_cast<float>(imu[i].get().get_value());
    }
    for (std::size_t i = 0; i < 3; ++i) {
        frame.gyroscope_xyz[i] = static_cast<float>(imu[4 + i].get().get_value());
        frame.accelerometer_xyz[i] = static_cast<float>(imu[7 + i].get().get_value());
    }
    frame.joint_position.resize(num_dofs_);
    frame.joint_velocity.resize(num_dofs_);
    for (std::size_t i = 0; i < num_dofs_; ++i) {
        frame.joint_position[i] = static_cast<float>(joint_pos[i].get().get_value());
        frame.joint_velocity[i] = static_cast<float>(joint_vel[i].get().get_value());
    }

    // Match the original state RL convention: x=ly, y=-lx, yaw=-rx.
    frame.commands_xyz = {
        static_cast<float>(ctrl_interfaces_.control_inputs_.ly),
        static_cast<float>(-ctrl_interfaces_.control_inputs_.lx),
        static_cast<float>(-ctrl_interfaces_.control_inputs_.rx),
    };

    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        frame.last_action = last_action_;
    }
}

std::vector<float> PolicyState::computeObservation(const rl_quadruped_controller::ProprioceptiveFrame& frame) const {
    if (!active_model_) {
        throw std::runtime_error("PolicyState: no active policy model while building an observation");
    }
    const auto& config = active_model_->config;
    std::vector<float> obs;
    obs.reserve(static_cast<std::size_t>(config.num_observations));

    for (const auto& observation : config.observations) {
        if (observation == "ang_vel") {
            for (std::size_t i = 0; i < 3; ++i) {
                obs.push_back(frame.gyroscope_xyz[i] * static_cast<float>(config.ang_vel_scale));
            }
        } else if (observation == "gravity_vec") {
            const auto gravity = rotateVectorInverse(frame.quaternion_wxyz, {0.0f, 0.0f, -1.0f});
            obs.insert(obs.end(), gravity.begin(), gravity.end());
        } else if (observation == "commands") {
            for (std::size_t i = 0; i < 3; ++i) {
                obs.push_back(frame.commands_xyz[i] * config.commands_scale[i]);
            }
        } else if (observation == "dof_pos") {
            for (std::size_t m = 0; m < config.model_to_robot.size(); ++m) {
                const std::size_t robot_index = static_cast<std::size_t>(config.model_to_robot[m]);
                obs.push_back((frame.joint_position[robot_index] - config.default_dof_pos[m]) * static_cast<float>(config.dof_pos_scale));
            }
        } else if (observation == "dof_vel") {
            for (std::size_t m = 0; m < config.model_to_robot.size(); ++m) {
                const std::size_t robot_index = static_cast<std::size_t>(config.model_to_robot[m]);
                obs.push_back(frame.joint_velocity[robot_index] * static_cast<float>(config.dof_vel_scale));
            }
        } else if (observation == "actions") {
            obs.insert(obs.end(), frame.last_action.begin(), frame.last_action.end());
        } else {
            throw std::invalid_argument("Unknown RL observation name: " + observation);
        }
    }
    return obs;
}

std::vector<float> PolicyState::clampObservation(std::vector<float> observation, const double limit_value) const {
    const float limit = static_cast<float>(limit_value);
    for (auto& value : observation) {
        value = clampValue(value, -limit, limit);
    }
    return observation;
}

void PolicyState::inferOnce(const rl_quadruped_controller::ProprioceptiveFrame& frame) {
    if (!active_model_ || !active_model_->backend) {
        throw std::runtime_error("PolicyState: no active policy model/backend");
    }
    const auto& config = active_model_->config;
    // The sampled frame captured state and last_action together at the same
    // controller tick. Using the frame's action avoids a time skew between the
    // state/action pair when inference overlaps the next sampler tick.
    std::vector<float> current = computeObservation(frame);
    if (current.size() != static_cast<std::size_t>(config.num_observations)) {
        throw std::runtime_error("Observation size mismatch for model '" + config.id + "': expects " + std::to_string(config.num_observations) + " values but observations list produced " +
                                 std::to_string(current.size()));
    }
    current = clampObservation(std::move(current), config.clip_obs);

    std::vector<float> model_input;
    if (history_) {
        history_->insert(current);
        if (config.history_order == "term") {
            std::vector<std::size_t> term_offsets;
            std::vector<std::size_t> term_widths;
            std::size_t offset = 0;
            for (const int width : config.observation_widths) {
                term_offsets.push_back(offset);
                term_widths.push_back(static_cast<std::size_t>(width));
                offset += static_cast<std::size_t>(width);
            }
            model_input = history_->getTermMajor(config.observations_history, term_offsets, term_widths);
        } else {
            model_input = history_->get(config.observations_history);
        }
    } else {
        model_input = current;
    }
    if (model_input.size() != config.modelInputSize()) {
        throw std::runtime_error("Policy input size mismatch for model '" + config.id + "': got " + std::to_string(model_input.size()) + ", expected " + std::to_string(config.modelInputSize()));
    }

    rl_inference::Tensor input;
    input.name = config.input_name;
    input.shape = {1, static_cast<int64_t>(model_input.size())};
    input.data = std::move(model_input);

    rl_inference::InferenceRequest request;
    request.inputs.push_back(std::move(input));
    const auto result = active_model_->backend->infer(request);
    if (result.outputs.empty()) {
        throw std::runtime_error("Inference backend returned no outputs");
    }

    const rl_inference::Tensor* action_tensor = nullptr;
    if (result.outputs.size() == 1) {
        action_tensor = &result.outputs[0];
    } else {
        const std::string wanted = toLower(config.output_name);
        for (const auto& output : result.outputs) {
            if (toLower(output.name) == wanted) {
                action_tensor = &output;
                break;
            }
        }
        if (!action_tensor) {
            for (const auto& output : result.outputs) {
                if (toLower(output.name).find("action") != std::string::npos) {
                    action_tensor = &output;
                    break;
                }
            }
        }
        if (!action_tensor) {
            throw std::runtime_error("Inference backend returned multiple outputs but none matches model output_name '" + config.output_name + "' or contains 'action'");
        }
    }

    const std::size_t num_dofs = static_cast<std::size_t>(config.num_of_dofs);
    if (action_tensor->data.size() != num_dofs || (!action_tensor->shape.empty() && action_tensor->numel() != static_cast<int64_t>(num_dofs))) {
        throw std::runtime_error("Inference action tensor must contain exactly " + std::to_string(num_dofs) + " float32 values (shape [1, " + std::to_string(num_dofs) +
                                 "]); got " + std::to_string(action_tensor->data.size()) + " values");
    }

    std::vector<float> raw_actions(num_dofs);
    for (std::size_t i = 0; i < raw_actions.size(); ++i) {
        raw_actions[i] = action_tensor->data[i];
    }

    // All action post-processing arrays are in model joint order; both the
    // `actions` observation and target commands are adapted through the manifest.
    const auto actions = config.clampAndApplyHipScale(raw_actions);
    const auto target_positions = config.targetPositionRobotOrder(actions);
    auto commanded_positions = target_positions;
    if (config.action_ema_alpha < 1.0) {
        if (!action_ema_initialized_) {
            action_ema_position_robot_ = frame.joint_position;
            action_ema_initialized_ = true;
        }
        const auto alpha = static_cast<float>(config.action_ema_alpha);
        for (std::size_t r = 0; r < num_dofs; ++r) {
            action_ema_position_robot_[r] += alpha * (target_positions[r] - action_ema_position_robot_[r]);
            commanded_positions[r] = action_ema_position_robot_[r];
        }
    }
    const auto kp = config.kpRobotOrder();
    const auto kd = config.kdRobotOrder();

    CommandState command;
    command.resize(num_dofs);
    for (std::size_t r = 0; r < num_dofs; ++r) {
        command.position[r] = static_cast<double>(commanded_positions[r]);
        command.kp[r] = static_cast<double>(kp[r]);
        command.kd[r] = static_cast<double>(kd[r]);
    }
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        last_action_ = actions;
        command_ = command;
    }
}

void PolicyState::setCommand() const {
    // Lock once and dispatch straight from command_; no per-tick vector copy.
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (std::size_t i = 0; i < num_dofs_; ++i) {
        ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(command_.position[i]);
        ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(command_.velocity[i]);
        ctrl_interfaces_.joint_torque_command_interface_[i].get().set_value(command_.torque[i]);
        ctrl_interfaces_.joint_kp_command_interface_[i].get().set_value(command_.kp[i]);
        ctrl_interfaces_.joint_kd_command_interface_[i].get().set_value(command_.kd[i]);
    }
}

void PolicyState::resetCommandState() {
    if (!active_model_) {
        return;
    }
    const auto& config = active_model_->config;
    const auto defaults = config.defaultPositionRobotOrder();
    const auto kp = config.kpRobotOrder();
    const auto kd = config.kdRobotOrder();
    CommandState initial;
    initial.resize(num_dofs_);
    for (std::size_t r = 0; r < num_dofs_; ++r) {
        initial.position[r] = static_cast<double>(defaults[r]);
        initial.kp[r] = static_cast<double>(kp[r]);
        initial.kd[r] = static_cast<double>(kd[r]);
    }
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_ = initial;
}
