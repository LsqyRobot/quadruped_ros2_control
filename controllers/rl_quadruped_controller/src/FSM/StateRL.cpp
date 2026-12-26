//
// v0.0.3: RL state with a 500 Hz proprioceptive observation queue, a locked
// 50 Hz sampler and a backend-agnostic 50 Hz inference worker.
//

#include "rl_quadruped_controller/FSM/StateRL.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/logging.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace
{
template <typename T>
std::vector<T> readVectorFromYaml(const YAML::Node& node)
{
  std::vector<T> values;
  values.reserve(node.size());
  for (const auto& value : node)
  {
    values.push_back(value.as<T>());
  }
  return values;
}

/**
 * Rotate a vector by the inverse of a unit quaternion (w, x, y, z).
 *
 * This is the same expression used by the original Torch-based implementation
 * (a - b + c with a = v(2*w^2-1), b = 2*w*(q_vec x v), c = 2*q_vec*(q_vec.v)).
 */
std::array<float, 3> rotateVectorInverse(
  const std::array<float, 4>& q_wxyz, const std::array<float, 3>& v)
{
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

float clampValue(const float value, const float low, const float high)
{
  return std::max(low, std::min(high, value));
}

}  // namespace

StateRL::StateRL(CtrlInterfaces& ctrl_interfaces,
                 CtrlComponent& ctrl_component,
                 const std::vector<double>& target_pos)
  : FSMState(FSMStateName::RL, "rl", ctrl_interfaces),
    node_(ctrl_component.node_),
    enable_estimator_(ctrl_component.enable_estimator_),
    estimator_(ctrl_component.estimator_)
{
  if (!node_)
  {
    throw std::runtime_error("StateRL: CtrlComponent::node_ is null");
  }
  auto get_or_declare = [this](const std::string& name, auto default_value) {
      using T = decltype(default_value);
      if (node_->has_parameter(name))
      {
        return node_->get_parameter(name).get_value<T>();
      }
      return node_->declare_parameter<T>(name, default_value);
    };

  auto get_numeric_parameter = [this](const std::string& name, double default_value) {
      if (!node_->has_parameter(name))
      {
        return node_->declare_parameter<double>(name, default_value);
      }
      const auto& parameter = node_->get_parameter(name);
      if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
      {
        return static_cast<double>(parameter.as_int());
      }
      if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
      {
        return parameter.as_double();
      }
      throw std::runtime_error("StateRL: parameter '" + name + "' must be numeric");
    };

  robot_pkg_ = get_or_declare(std::string("robot_pkg"), robot_pkg_);
  model_folder_ = get_or_declare(std::string("model_folder"), model_folder_);
  use_rl_thread_ = get_or_declare(std::string("use_rl_thread"), use_rl_thread_);
  observation_rate_hz_ = get_numeric_parameter("observation_rate_hz", observation_rate_hz_);
  inference_rate_hz_ = get_numeric_parameter("inference_rate_hz", inference_rate_hz_);
  observation_queue_size_ = static_cast<std::size_t>(
    get_or_declare(std::string("observation_queue_size"), static_cast<int>(observation_queue_size_)));
  inference_backend_name_ = get_or_declare(std::string("inference_backend"), inference_backend_name_);
  inference_model_ = get_or_declare(std::string("inference_model"), inference_model_);

  if (observation_rate_hz_ <= 0.0)
  {
    throw std::runtime_error("StateRL: observation_rate_hz must be positive");
  }
  if (inference_rate_hz_ <= 0.0)
  {
    throw std::runtime_error("StateRL: inference_rate_hz must be positive");
  }
  if (observation_queue_size_ == 0)
  {
    throw std::runtime_error("StateRL: observation_queue_size must be positive");
  }
  if (target_pos.size() != rl_quadruped_controller::kProprioceptiveJointCount)
  {
    throw std::runtime_error("StateRL: expected 12 target joint positions, got " +
                             std::to_string(target_pos.size()));
  }

  init_pos_.assign(target_pos.begin(), target_pos.end());

  RCLCPP_INFO(node_->get_logger(), "Using robot model from %s", robot_pkg_.c_str());
  const std::string package_share_directory =
    ament_index_cpp::get_package_share_directory(robot_pkg_);
  const std::string model_path = package_share_directory + "/config/" + model_folder_;

  // read params from yaml
  loadYaml(model_path);

  if (!params_.observations_history.empty())
  {
    history_ = std::make_unique<rl_quadruped_controller::ObservationHistory>(
      static_cast<std::size_t>(params_.num_observations),
      params_.observations_history.size());
  }

  observation_ = std::make_unique<rl_quadruped_controller::ProprioceptiveObservation>(
    observation_rate_hz_, observation_queue_size_);
  inference_queue_ =
    std::make_unique<rl_quadruped_controller::ObservationQueue<
      rl_quadruped_controller::ProprioceptiveFrame>>(observation_queue_size_);

  const auto available = rl_inference::availableInferenceBackends();
  std::string available_text;
  for (const auto& backend : available)
  {
    if (!available_text.empty()) available_text += ", ";
    available_text += backend;
  }
  RCLCPP_INFO(node_->get_logger(),
              "RL inference: requested backend '%s'; available: [%s]",
              inference_backend_name_.c_str(), available_text.c_str());

  backend_ = rl_inference::createInferenceBackend(inference_backend_name_);
  std::string model_file = inference_model_;
  if (model_file.empty())
  {
    model_file = params_.model_name;
    if (inference_backend_name_ != "torch")
    {
      // For converted policies the .pt and .onnx/.mnn files share a stem, so
      // `inference_backend: onnx|mnn` alone is enough when the converted asset
      // sits next to the TorchScript model. An explicit inference_model always
      // wins; if neither exists, fail with a clear message.
      const std::string backend_suffix = "." + inference_backend_name_;
      const auto dot = model_file.find_last_of('.');
      const auto slash = model_file.find_last_of("/\\");
      const bool has_extension = dot != std::string::npos &&
                                 (slash == std::string::npos || dot > slash);
      if (!has_extension || model_file.substr(dot) != backend_suffix)
      {
        const std::string converted =
          (has_extension ? model_file.substr(0, dot) : model_file) + backend_suffix;
        std::error_code ec;
        if (std::filesystem::exists(std::filesystem::path(model_path) / converted, ec))
        {
          model_file = converted;
        }
        else
        {
          throw std::runtime_error(
            "inference_model is empty and converted policy '" + converted +
            "' was not found for backend '" + inference_backend_name_ +
            "'; convert the .pt policy or set inference_model explicitly");
        }
      }
    }
  }
  const std::string model_file_path = model_path + "/" + model_file;
  RCLCPP_INFO(node_->get_logger(), "Loading RL model '%s' with backend '%s'",
              model_file_path.c_str(), inference_backend_name_.c_str());
  backend_->load(model_file_path);
  RCLCPP_INFO(node_->get_logger(), "Loaded RL model '%s' (%zu inputs, %zu outputs)",
              model_file_path.c_str(), backend_->inputNames().size(), backend_->outputNames().size());

  RCLCPP_INFO(node_->get_logger(),
              "RL observation pipeline configured: observation_rate=%.1f Hz, inference_rate=%.1f Hz, "
              "queue_size=%zu, controller_update_rate=%d Hz",
              observation_rate_hz_, inference_rate_hz_, observation_queue_size_,
              ctrl_interfaces_.frequency_);
  const double controller_rate = static_cast<double>(ctrl_interfaces_.frequency_);
  if (observation_rate_hz_ > controller_rate + 0.5)
  {
    RCLCPP_WARN(node_->get_logger(),
                "observation_rate_hz (%.1f) exceeds controller update_rate (%.1f Hz); actual "
                "observation updates are capped by the controller/controller_manager tick",
                observation_rate_hz_, controller_rate);
  }
  else if (std::abs(observation_rate_hz_ - controller_rate) > 0.5)
  {
    RCLCPP_INFO(node_->get_logger(),
                "Observation updates will be rate-limited to %.1f Hz while the controller ticks at "
                "%.1f Hz", observation_rate_hz_, controller_rate);
  }
}

StateRL::~StateRL()
{
  stopWorkers();
}

void StateRL::enter()
{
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
  if (history_)
  {
    history_->clear();
  }
  last_action_.fill(0.0f);
  resetCommandState();

  running_.store(true);
  next_sync_tick_ = Clock::now();
  next_observation_tick_ = Clock::now();
  if (use_rl_thread_)
  {
    startWorkers();
  }
  RCLCPP_INFO(node_->get_logger(),
              "RL observation pipeline started: %s, target update %.1f Hz, sample/inference %.1f Hz, "
              "queue %zu frames",
              use_rl_thread_ ? "threaded" : "synchronous", observation_rate_hz_, inference_rate_hz_,
              observation_queue_size_);
}

void StateRL::run(const rclcpp::Time&/*time*/, const rclcpp::Duration&/*period*/)
{
  if (!running_.load() || !observation_)
  {
    return;
  }

  const auto now = Clock::now();
  bool capture_observation = true;
  if (observation_rate_hz_ + 0.5 < static_cast<double>(ctrl_interfaces_.frequency_))
  {
    if (now < next_observation_tick_)
    {
      capture_observation = false;
    }
    else
    {
      const auto observation_period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / observation_rate_hz_));
      next_observation_tick_ = now + observation_period;
    }
  }

  if (capture_observation)
  {
    auto frame = rl_quadruped_controller::ProprioceptiveFrame{};
    captureProprioceptiveFrame(frame);
    observation_->update(frame);
    observation_updates_.fetch_add(1);
  }

  if (!use_rl_thread_)
  {
    runSynchronousInference();
  }
  setCommand();
  maybeLogStats(now);
}

void StateRL::exit()
{
  stopWorkers();
  running_.store(false);
  if (observation_)
  {
    observation_->reset();
  }
  if (inference_queue_)
  {
    inference_queue_->clear();
  }
  if (history_)
  {
    history_->clear();
  }
  last_action_.fill(0.0f);
}

FSMStateName StateRL::checkChange()
{
  if (enable_estimator_ && estimator_ && !estimator_->safety())
  {
    return FSMStateName::PASSIVE;
  }
  switch (ctrl_interfaces_.control_inputs_.command)
  {
  case 1:
    return FSMStateName::PASSIVE;
  case 2:
    return FSMStateName::FIXEDDOWN;
  default:
    return FSMStateName::RL;
  }
}

void StateRL::startWorkers()
{
  if (!use_rl_thread_ || sampler_thread_.joinable() || inference_thread_.joinable())
  {
    return;
  }
  sampler_thread_ = std::thread(&StateRL::samplerLoop, this);
  inference_thread_ = std::thread(&StateRL::inferenceLoop, this);
}

void StateRL::stopWorkers()
{
  running_.store(false);
  worker_cv_.notify_all();
  if (sampler_thread_.joinable())
  {
    sampler_thread_.join();
  }
  if (inference_thread_.joinable())
  {
    inference_thread_.join();
  }
}

void StateRL::samplerLoop()
{
  const auto period = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(1.0 / inference_rate_hz_));
  auto next_tick = Clock::now() + period;
  while (running_.load())
  {
    std::unique_lock<std::mutex> lock(worker_mutex_);
    worker_cv_.wait_until(lock, next_tick, [this] { return !running_.load(); });
    if (!running_.load())
    {
      break;
    }
    lock.unlock();

    rl_quadruped_controller::ProprioceptiveFrame frame;
    if (observation_ && observation_->latest(frame))
    {
      inference_queue_->push(frame);
      sampled_frames_.fetch_add(1);
      worker_cv_.notify_all();
    }

    next_tick += period;
    const auto now = Clock::now();
    if (next_tick < now - period)
    {
      next_tick = now + period;
    }
  }
}

void StateRL::inferenceLoop()
{
  while (running_.load())
  {
    rl_quadruped_controller::ProprioceptiveFrame frame;
    {
      std::unique_lock<std::mutex> lock(worker_mutex_);
      worker_cv_.wait_for(lock, std::chrono::milliseconds(100), [this] {
        return !running_.load() || (inference_queue_ && !inference_queue_->empty());
      });
      if (!running_.load())
      {
        break;
      }
    }
    if (!inference_queue_ || !inference_queue_->popLatest(frame))
    {
      continue;
    }
    try
    {
      inferOnce(frame);
      inference_runs_.fetch_add(1);
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(node_->get_logger(), "RL inference failed: %s", e.what());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
}

void StateRL::runSynchronousInference()
{
  const auto now = Clock::now();
  if (now < next_sync_tick_)
  {
    return;
  }
  const auto period = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(1.0 / inference_rate_hz_));
  next_sync_tick_ = now + period;

  rl_quadruped_controller::ProprioceptiveFrame frame;
  if (!observation_ || !observation_->latest(frame))
  {
    return;
  }
  inference_queue_->push(frame);
  sampled_frames_.fetch_add(1);

  rl_quadruped_controller::ProprioceptiveFrame sampled;
  if (inference_queue_->popLatest(sampled))
  {
    try
    {
      inferOnce(sampled);
      inference_runs_.fetch_add(1);
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(node_->get_logger(), "RL inference failed: %s", e.what());
    }
  }
}

void StateRL::maybeLogStats(const Clock::time_point now)
{
  const double elapsed = std::chrono::duration<double>(now - stats_time_).count();
  if (elapsed < 2.0)
  {
    return;
  }
  const auto updates = observation_updates_.load();
  const auto samples = sampled_frames_.load();
  const auto inferences = inference_runs_.load();
  RCLCPP_INFO(node_->get_logger(),
              "RL observation pipeline stats: updates=%.1f Hz, sampled=%.1f Hz, inference=%.1f Hz, "
              "obs_queue=%zu/%zu, sampled_queue=%zu/%zu, obs_updates=%llu, obs_dropped=%llu, "
              "inference_runs=%llu, backend=%s",
              static_cast<double>(updates - last_stats_updates_) / elapsed,
              static_cast<double>(samples - last_stats_samples_) / elapsed,
              static_cast<double>(inferences - last_stats_inferences_) / elapsed,
              observation_ ? observation_->size() : 0,
              observation_ ? observation_->queueCapacity() : 0,
              inference_queue_ ? inference_queue_->size() : 0,
              inference_queue_ ? inference_queue_->capacity() : 0,
              static_cast<unsigned long long>(updates),
              static_cast<unsigned long long>(observation_ ? observation_->droppedCount() : 0),
              static_cast<unsigned long long>(inferences),
              inference_backend_name_.c_str());

  stats_time_ = now;
  last_stats_updates_ = updates;
  last_stats_samples_ = samples;
  last_stats_inferences_ = inferences;
}

void StateRL::captureProprioceptiveFrame(
  rl_quadruped_controller::ProprioceptiveFrame& frame)
{
  frame.stamp = Clock::now();
  frame.sequence = observation_sequence_++;

  const auto& imu = ctrl_interfaces_.imu_state_interface_;
  const auto& joint_pos = ctrl_interfaces_.joint_position_state_interface_;
  const auto& joint_vel = ctrl_interfaces_.joint_velocity_state_interface_;
  if (imu.size() < 10 || joint_pos.size() < 12 || joint_vel.size() < 12)
  {
    return;
  }

  for (std::size_t i = 0; i < 4; ++i)
  {
    frame.quaternion_wxyz[i] = static_cast<float>(imu[i].get().get_value());
  }
  for (std::size_t i = 0; i < 3; ++i)
  {
    frame.gyroscope_xyz[i] = static_cast<float>(imu[4 + i].get().get_value());
    frame.accelerometer_xyz[i] = static_cast<float>(imu[7 + i].get().get_value());
  }
  for (std::size_t i = 0; i < 12; ++i)
  {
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

  if (enable_estimator_ && estimator_)
  {
    const auto velocity = estimator_->getVelocity();
    for (std::size_t i = 0; i < 3; ++i)
    {
      frame.base_linear_velocity_xyz[i] = static_cast<float>(velocity[i]);
    }
    frame.has_base_linear_velocity = true;
  }
}

std::vector<float> StateRL::computeObservation(
  const rl_quadruped_controller::ProprioceptiveFrame& frame,
  const std::array<float, rl_quadruped_controller::kProprioceptiveJointCount>& last_action) const
{
  std::vector<float> obs;
  obs.reserve(static_cast<std::size_t>(params_.num_observations));

  for (const auto& observation : params_.observations)
  {
    if (observation == "lin_vel")
    {
      for (std::size_t i = 0; i < 3; ++i)
      {
        obs.push_back(frame.base_linear_velocity_xyz[i] * static_cast<float>(params_.lin_vel_scale));
      }
    }
    else if (observation == "ang_vel")
    {
      for (std::size_t i = 0; i < 3; ++i)
      {
        obs.push_back(frame.gyroscope_xyz[i] * static_cast<float>(params_.ang_vel_scale));
      }
    }
    else if (observation == "gravity_vec")
    {
      const auto gravity = rotateVectorInverse(frame.quaternion_wxyz, {0.0f, 0.0f, -1.0f});
      obs.insert(obs.end(), gravity.begin(), gravity.end());
    }
    else if (observation == "commands")
    {
      for (std::size_t i = 0; i < 3; ++i)
      {
        obs.push_back(frame.commands_xyz[i] * params_.commands_scale[i]);
      }
    }
    else if (observation == "dof_pos")
    {
      for (std::size_t i = 0; i < 12; ++i)
      {
        obs.push_back(
          (frame.joint_position[i] - params_.default_dof_pos[i]) *
          static_cast<float>(params_.dof_pos_scale));
      }
    }
    else if (observation == "dof_vel")
    {
      for (std::size_t i = 0; i < 12; ++i)
      {
        obs.push_back(frame.joint_velocity[i] * static_cast<float>(params_.dof_vel_scale));
      }
    }
    else if (observation == "actions")
    {
      obs.insert(obs.end(), last_action.begin(), last_action.end());
    }
    else
    {
      throw std::invalid_argument("Unknown RL observation name: " + observation);
    }
  }
  return obs;
}

std::vector<float> StateRL::clampObservation(std::vector<float> observation) const
{
  const float limit = static_cast<float>(params_.clip_obs);
  for (auto& value : observation)
  {
    value = clampValue(value, -limit, limit);
  }
  return observation;
}

void StateRL::inferOnce(const rl_quadruped_controller::ProprioceptiveFrame& frame)
{
  // The sampled frame captured state and last_action together at the same
  // controller tick. Using the frame's action avoids a time skew between the
  // state/action pair when inference overlaps the next sampler tick.
  const auto& previous_actions = frame.last_action;
  std::vector<float> current = computeObservation(frame, previous_actions);
  if (current.size() != static_cast<std::size_t>(params_.num_observations))
  {
    throw std::runtime_error(
      "Observation size mismatch: config expects " + std::to_string(params_.num_observations) +
      " values but observations list produced " + std::to_string(current.size()));
  }
  current = clampObservation(std::move(current));

  std::vector<float> model_input;
  if (history_)
  {
    history_->insert(current);
    model_input = history_->get(params_.observations_history);
  }
  else
  {
    model_input = current;
  }

  rl_inference::Tensor input;
  input.name = "observations";
  input.shape = {1, static_cast<int64_t>(model_input.size())};
  input.data = std::move(model_input);

  rl_inference::InferenceRequest request;
  request.inputs.push_back(std::move(input));
  const auto result = backend_->infer(request);
  if (result.outputs.empty())
  {
    throw std::runtime_error("Inference backend returned no outputs");
  }

  const rl_inference::Tensor* action_tensor = nullptr;
  if (result.outputs.size() == 1)
  {
    action_tensor = &result.outputs[0];
  }
  else
  {
    for (const auto& output : result.outputs)
    {
      std::string lower_name = output.name;
      std::transform(lower_name.begin(), lower_name.end(), lower_name.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (lower_name.find("action") != std::string::npos)
      {
        action_tensor = &output;
        break;
      }
    }
    if (!action_tensor)
    {
      throw std::runtime_error(
        "Inference backend returned multiple outputs but none is named like 'actions'");
    }
  }

  if (action_tensor->data.size() != 12 ||
      (!action_tensor->shape.empty() && action_tensor->numel() != 12))
  {
    throw std::runtime_error(
      "Inference action tensor must contain exactly 12 float32 values (shape [1, 12]); got " +
      std::to_string(action_tensor->data.size()) + " values");
  }

  const auto& raw_actions = action_tensor->data;
  std::array<float, rl_quadruped_controller::kProprioceptiveJointCount> actions{};
  for (std::size_t i = 0; i < actions.size(); ++i)
  {
    actions[i] = raw_actions[i];
  }

  if (params_.clip_actions_lower.size() == 12 && params_.clip_actions_upper.size() == 12)
  {
    for (std::size_t i = 0; i < actions.size(); ++i)
    {
      actions[i] = clampValue(actions[i], params_.clip_actions_lower[i], params_.clip_actions_upper[i]);
    }
  }
  else
  {
    if (params_.clip_actions_lower.size() == 12)
    {
      for (std::size_t i = 0; i < actions.size(); ++i)
      {
        actions[i] = std::max(actions[i], params_.clip_actions_lower[i]);
      }
    }
    if (params_.clip_actions_upper.size() == 12)
    {
      for (std::size_t i = 0; i < actions.size(); ++i)
      {
        actions[i] = std::min(actions[i], params_.clip_actions_upper[i]);
      }
    }
  }

  for (const int index : params_.hip_scale_reduction_indices)
  {
    if (index >= 0 && index < static_cast<int>(actions.size()))
    {
      actions[static_cast<std::size_t>(index)] *= static_cast<float>(params_.hip_scale_reduction);
    }
  }

  std::array<double, 12> target_position{};
  std::array<double, 12> target_kp{};
  std::array<double, 12> target_kd{};
  for (std::size_t i = 0; i < 12; ++i)
  {
    const float scaled = actions[i] * static_cast<float>(params_.action_scale);
    target_position[i] = static_cast<double>(scaled + params_.default_dof_pos[i]);
    target_kp[i] = static_cast<double>(params_.rl_kp[i]);
    target_kd[i] = static_cast<double>(params_.rl_kd[i]);
  }

  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    last_action_ = actions;
    command_.position = target_position;
    command_.velocity.fill(0.0);
    command_.torque.fill(0.0);
    command_.kp = target_kp;
    command_.kd = target_kd;
  }
}

void StateRL::setCommand() const
{
  CommandState command;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command = command_;
  }
  for (std::size_t i = 0; i < 12; ++i)
  {
    ctrl_interfaces_.joint_position_command_interface_[i].get().set_value(
      command.position[i]);
    ctrl_interfaces_.joint_velocity_command_interface_[i].get().set_value(
      command.velocity[i]);
    ctrl_interfaces_.joint_torque_command_interface_[i].get().set_value(
      command.torque[i]);
    ctrl_interfaces_.joint_kp_command_interface_[i].get().set_value(command.kp[i]);
    ctrl_interfaces_.joint_kd_command_interface_[i].get().set_value(command.kd[i]);
  }
}

void StateRL::resetCommandState()
{
  CommandState initial;
  for (std::size_t i = 0; i < 12; ++i)
  {
    initial.position[i] = static_cast<double>(params_.default_dof_pos[i]);
    initial.kp[i] = static_cast<double>(params_.rl_kp[i]);
    initial.kd[i] = static_cast<double>(params_.rl_kd[i]);
  }
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_ = initial;
}

void StateRL::loadYaml(const std::string& config_path)
{
  YAML::Node config;
  const std::string file = config_path + "/config.yaml";
  try
  {
    config = YAML::LoadFile(file);
  }
  catch (const YAML::Exception& e)
  {
    throw std::runtime_error("StateRL: cannot load model config '" + file + "': " + e.what());
  }

  try
  {
    auto required = [&config](const char* key) -> YAML::Node {
        if (!config[key] || config[key].IsNull())
        {
          throw std::runtime_error(std::string("missing config key '") + key + "'");
        }
        return config[key];
      };

    params_.model_name = required("model_name").as<std::string>();
    params_.framework = required("framework").as<std::string>();
    params_.num_observations = required("num_observations").as<int>();
    params_.observations = readVectorFromYaml<std::string>(required("observations"));
    params_.num_of_dofs = required("num_of_dofs").as<int>();
    if (params_.num_of_dofs != 12)
    {
      throw std::runtime_error(
        "only Go2 12-DoF models are supported, got num_of_dofs=" +
        std::to_string(params_.num_of_dofs));
    }
    if (static_cast<int>(params_.observations.size()) <= 0 || params_.num_observations <= 0)
    {
      throw std::runtime_error("num_observations/observations must not be empty");
    }

    if (config["observations_history"] && !config["observations_history"].IsNull())
    {
      params_.observations_history =
        readVectorFromYaml<int>(config["observations_history"]);
    }
    else
    {
      params_.observations_history.clear();
    }
    if (config["decimation"] && !config["decimation"].IsNull())
    {
      params_.decimation = config["decimation"].as<int>();
    }

    params_.clip_obs = required("clip_obs").as<double>();
    params_.action_scale = required("action_scale").as<double>();
    params_.hip_scale_reduction = required("hip_scale_reduction").as<double>();
    if (config["hip_scale_reduction_indices"] && !config["hip_scale_reduction_indices"].IsNull())
    {
      params_.hip_scale_reduction_indices =
        readVectorFromYaml<int>(config["hip_scale_reduction_indices"]);
    }
    else
    {
      params_.hip_scale_reduction_indices.clear();
    }
    params_.lin_vel_scale = required("lin_vel_scale").as<double>();
    params_.ang_vel_scale = required("ang_vel_scale").as<double>();
    params_.dof_pos_scale = required("dof_pos_scale").as<double>();
    params_.dof_vel_scale = required("dof_vel_scale").as<double>();

    // Preserve the original (v0.0.2) command-observation scaling for all
    // existing policies: [lin_vel_scale, lin_vel_scale, ang_vel_scale].
    // (The YAML commands_scale field is intentionally not used here; the
    // robot_lab asset has [1,1,1] while its policy was trained/evaluated with
    // the lin/ang scales in the old code.)
    params_.commands_scale = {
      static_cast<float>(params_.lin_vel_scale),
      static_cast<float>(params_.lin_vel_scale),
      static_cast<float>(params_.ang_vel_scale),
    };

    params_.rl_kp = readVectorFromYaml<float>(required("rl_kp"));
    params_.rl_kd = readVectorFromYaml<float>(required("rl_kd"));
    if (params_.rl_kp.size() != 12 || params_.rl_kd.size() != 12)
    {
      throw std::runtime_error("rl_kp and rl_kd must each have 12 values");
    }
    if (config["torque_limits"] && !config["torque_limits"].IsNull())
    {
      params_.torque_limits = readVectorFromYaml<float>(config["torque_limits"]);
    }
    if (config["clip_actions_lower"] && !config["clip_actions_lower"].IsNull())
    {
      params_.clip_actions_lower = readVectorFromYaml<float>(config["clip_actions_lower"]);
    }
    if (config["clip_actions_upper"] && !config["clip_actions_upper"].IsNull())
    {
      params_.clip_actions_upper = readVectorFromYaml<float>(config["clip_actions_upper"]);
    }
    if ((!params_.clip_actions_lower.empty() && params_.clip_actions_lower.size() != 12) ||
        (!params_.clip_actions_upper.empty() && params_.clip_actions_upper.size() != 12))
    {
      throw std::runtime_error("clip_actions_lower/upper must each have 12 values when set");
    }

    params_.default_dof_pos = init_pos_;
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("StateRL: invalid model config '" + file + "': " + e.what());
  }
}
