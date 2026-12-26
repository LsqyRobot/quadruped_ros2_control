//
// v0.0.3: RL state with a 500 Hz proprioceptive observation queue, a locked
// 50 Hz sampler and a backend-agnostic 50 Hz inference worker.
// v0.0.4: the active policy/model snapshot comes from RLModelManager. Model
// manifests may use a different joint order than robot_control.yaml's `joints`;
// PolicyModelConfig adapts observations and targets in both directions.
//

#include "rl_quadruped_controller/FSM/StateRL.h"

#include <rclcpp/logging.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace
{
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

std::string toLower(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}
}  // namespace

StateRL::StateRL(CtrlInterfaces& ctrl_interfaces, CtrlComponent& ctrl_component)
  : FSMState(FSMStateName::RL, "rl", ctrl_interfaces),
    node_(ctrl_component.node_),
    model_manager_(ctrl_component.model_manager_)
{
  if (!node_)
  {
    throw std::runtime_error("StateRL: CtrlComponent::node_ is null");
  }
  if (!model_manager_)
  {
    throw std::runtime_error("StateRL: CtrlComponent::model_manager_ is null");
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

  use_rl_thread_ = get_or_declare(std::string("use_rl_thread"), use_rl_thread_);
  observation_rate_hz_ = get_numeric_parameter("observation_rate_hz", observation_rate_hz_);
  inference_rate_hz_ = get_numeric_parameter("inference_rate_hz", inference_rate_hz_);
  observation_queue_size_ = static_cast<std::size_t>(
    get_or_declare(std::string("observation_queue_size"), static_cast<int>(observation_queue_size_)));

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

  observation_ = std::make_unique<rl_quadruped_controller::ProprioceptiveObservation>(
    observation_rate_hz_, observation_queue_size_);
  inference_queue_ =
    std::make_unique<rl_quadruped_controller::ObservationQueue<
      rl_quadruped_controller::ProprioceptiveFrame>>(observation_queue_size_);

  const auto active = model_manager_->activeModel();
  if (!active)
  {
    throw std::runtime_error("StateRL: RLModelManager has no active model");
  }
  configureForModel(active);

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

void StateRL::configureForModel(
  const std::shared_ptr<const rl_quadruped_controller::LoadedPolicyModel>& model)
{
  if (!model || !model->backend)
  {
    throw std::runtime_error("StateRL: cannot configure a null/incomplete policy model");
  }
  active_model_ = model;
  const auto& config = active_model_->config;

  history_.reset();
  if (!config.observations_history.empty())
  {
    history_ = std::make_unique<rl_quadruped_controller::ObservationHistory>(
      static_cast<std::size_t>(config.num_observations), config.observations_history.size());
  }
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    last_action_.fill(0.0f);
    backend_name_ = active_model_->backend_name;
  }
  resetCommandState();

  RCLCPP_INFO(node_->get_logger(),
              "Loaded RL model '%s' (%zu inputs, %zu outputs) with backend '%s'",
              active_model_->model_file.c_str(), active_model_->backend->inputNames().size(),
              active_model_->backend->outputNames().size(), active_model_->backend_name.c_str());

  std::ostringstream joint_order;
  for (std::size_t i = 0; i < config.joint_order.size(); ++i)
  {
    if (i != 0)
    {
      joint_order << ", ";
    }
    joint_order << config.joint_order[i];
  }
  RCLCPP_INFO(node_->get_logger(),
              "RL policy model active: id='%s', backend='%s', file='%s', input='%s', output='%s', "
              "obs=%d, history_steps=%zu, input_width=%zu, joint_order=[%s]",
              config.id.c_str(), active_model_->backend_name.c_str(),
              active_model_->model_file.c_str(), config.input_name.c_str(),
              config.output_name.c_str(), config.num_observations, config.historySteps(),
              config.modelInputSize(), joint_order.str().c_str());
}

bool StateRL::refreshActiveModel(const bool apply_pending)
{
  if (apply_pending && model_manager_->hasPending())
  {
    std::string error;
    const bool applied = model_manager_->applyPending(&error);
    if (!error.empty())
    {
      RCLCPP_ERROR(node_->get_logger(), "RL policy model switch failed: %s", error.c_str());
    }
    // If the pending load failed, keep the old active model; the manager
    // already cleared the failed pending request and log above records why.
    (void)applied;
  }

  const auto model = model_manager_->activeModel();
  if (!model)
  {
    throw std::runtime_error("StateRL: RLModelManager has no active model");
  }
  if (active_model_ && active_model_.get() == model.get())
  {
    return false;
  }

  const std::string previous = active_model_ ? active_model_->config.id : std::string("<none>");
  configureForModel(model);
  // Drop any frames/observations captured with the old policy so the first
  // inference for the new model starts from a clean state/action pair.
  if (observation_)
  {
    observation_->reset();
  }
  if (inference_queue_)
  {
    inference_queue_->clear();
  }
  min_valid_sequence_.store(observation_sequence_.load());
  RCLCPP_INFO(node_->get_logger(), "Switched RL policy model from '%s' to '%s'",
              previous.c_str(), model->config.id.c_str());
  return true;
}

void StateRL::enter()
{
  refreshActiveModel(true);
  enter_time_ = Clock::now();
  stats_time_ = enter_time_;
  observation_sequence_.store(0);
  min_valid_sequence_.store(0);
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
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    last_action_.fill(0.0f);
  }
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
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    last_action_.fill(0.0f);
  }
}

FSMStateName StateRL::checkChange()
{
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
      const bool switched = refreshActiveModel(true);
      if (switched)
      {
        // The new policy starts from a cleared history/action state.
        frame.last_action.fill(0.0f);
      }
      else if (frame.sequence < min_valid_sequence_.load())
      {
        // A frame sampled from the old model before the switch raced with the
        // queue reset; ignore it and wait for a post-switch observation.
        continue;
      }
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
  try
  {
    if (refreshActiveModel(true))
    {
      frame.last_action.fill(0.0f);
    }
    else if (frame.sequence < min_valid_sequence_.load())
    {
      return;
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(node_->get_logger(), "RL policy model refresh failed: %s", e.what());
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
  std::string backend_name;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    backend_name = backend_name_;
  }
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
              backend_name.c_str());

  stats_time_ = now;
  last_stats_updates_ = updates;
  last_stats_samples_ = samples;
  last_stats_inferences_ = inferences;
}

void StateRL::captureProprioceptiveFrame(
  rl_quadruped_controller::ProprioceptiveFrame& frame)
{
  frame.stamp = Clock::now();
  frame.sequence = observation_sequence_.fetch_add(1);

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
}

std::vector<float> StateRL::computeObservation(
  const rl_quadruped_controller::ProprioceptiveFrame& frame) const
{
  if (!active_model_)
  {
    throw std::runtime_error("StateRL: no active policy model while building an observation");
  }
  const auto& config = active_model_->config;
  std::vector<float> obs;
  obs.reserve(static_cast<std::size_t>(config.num_observations));

  for (const auto& observation : config.observations)
  {
    if (observation == "ang_vel")
    {
      for (std::size_t i = 0; i < 3; ++i)
      {
        obs.push_back(frame.gyroscope_xyz[i] * static_cast<float>(config.ang_vel_scale));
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
        obs.push_back(frame.commands_xyz[i] * config.commands_scale[i]);
      }
    }
    else if (observation == "dof_pos")
    {
      for (std::size_t m = 0; m < rl_quadruped_controller::kPolicyJointCount; ++m)
      {
        const std::size_t robot_index =
          static_cast<std::size_t>(config.model_to_robot[m]);
        obs.push_back(
          (frame.joint_position[robot_index] - config.default_dof_pos[m]) *
          static_cast<float>(config.dof_pos_scale));
      }
    }
    else if (observation == "dof_vel")
    {
      for (std::size_t m = 0; m < rl_quadruped_controller::kPolicyJointCount; ++m)
      {
        const std::size_t robot_index =
          static_cast<std::size_t>(config.model_to_robot[m]);
        obs.push_back(frame.joint_velocity[robot_index] * static_cast<float>(config.dof_vel_scale));
      }
    }
    else if (observation == "actions")
    {
      obs.insert(obs.end(), frame.last_action.begin(), frame.last_action.end());
    }
    else
    {
      throw std::invalid_argument("Unknown RL observation name: " + observation);
    }
  }
  return obs;
}

std::vector<float> StateRL::clampObservation(
  std::vector<float> observation, const double limit_value) const
{
  const float limit = static_cast<float>(limit_value);
  for (auto& value : observation)
  {
    value = clampValue(value, -limit, limit);
  }
  return observation;
}

void StateRL::inferOnce(const rl_quadruped_controller::ProprioceptiveFrame& frame)
{
  if (!active_model_ || !active_model_->backend)
  {
    throw std::runtime_error("StateRL: no active policy model/backend");
  }
  const auto& config = active_model_->config;
  // The sampled frame captured state and last_action together at the same
  // controller tick. Using the frame's action avoids a time skew between the
  // state/action pair when inference overlaps the next sampler tick.
  std::vector<float> current = computeObservation(frame);
  if (current.size() != static_cast<std::size_t>(config.num_observations))
  {
    throw std::runtime_error(
      "Observation size mismatch for model '" + config.id + "': expects " +
      std::to_string(config.num_observations) + " values but observations list produced " +
      std::to_string(current.size()));
  }
  current = clampObservation(std::move(current), config.clip_obs);

  std::vector<float> model_input;
  if (history_)
  {
    history_->insert(current);
    model_input = history_->get(config.observations_history);
  }
  else
  {
    model_input = current;
  }
  if (model_input.size() != config.modelInputSize())
  {
    throw std::runtime_error(
      "Policy input size mismatch for model '" + config.id + "': got " +
      std::to_string(model_input.size()) + ", expected " +
      std::to_string(config.modelInputSize()));
  }

  rl_inference::Tensor input;
  input.name = config.input_name;
  input.shape = {1, static_cast<int64_t>(model_input.size())};
  input.data = std::move(model_input);

  rl_inference::InferenceRequest request;
  request.inputs.push_back(std::move(input));
  const auto result = active_model_->backend->infer(request);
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
    const std::string wanted = toLower(config.output_name);
    for (const auto& output : result.outputs)
    {
      if (toLower(output.name) == wanted)
      {
        action_tensor = &output;
        break;
      }
    }
    if (!action_tensor)
    {
      for (const auto& output : result.outputs)
      {
        if (toLower(output.name).find("action") != std::string::npos)
        {
          action_tensor = &output;
          break;
        }
      }
    }
    if (!action_tensor)
    {
      throw std::runtime_error(
        "Inference backend returned multiple outputs but none matches model output_name '" +
        config.output_name + "' or contains 'action'");
    }
  }

  if (action_tensor->data.size() != rl_quadruped_controller::kPolicyJointCount ||
      (!action_tensor->shape.empty() &&
       action_tensor->numel() != static_cast<int64_t>(rl_quadruped_controller::kPolicyJointCount)))
  {
    throw std::runtime_error(
      "Inference action tensor must contain exactly 12 float32 values (shape [1, 12]); got " +
      std::to_string(action_tensor->data.size()) + " values");
  }

  std::array<float, rl_quadruped_controller::kPolicyJointCount> raw_actions{};
  for (std::size_t i = 0; i < raw_actions.size(); ++i)
  {
    raw_actions[i] = action_tensor->data[i];
  }

  // All action post-processing arrays are in model joint order; both the
  // `actions` observation and target commands are adapted through the manifest.
  const auto actions = config.clampAndApplyHipScale(raw_actions);
  const auto target_positions = config.targetPositionRobotOrder(actions);
  const auto kp = config.kpRobotOrder();
  const auto kd = config.kdRobotOrder();

  CommandState command;
  for (std::size_t r = 0; r < rl_quadruped_controller::kPolicyJointCount; ++r)
  {
    command.position[r] = static_cast<double>(target_positions[r]);
    command.kp[r] = static_cast<double>(kp[r]);
    command.kd[r] = static_cast<double>(kd[r]);
  }
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    last_action_ = actions;
    command_ = command;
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
  if (!active_model_)
  {
    return;
  }
  const auto& config = active_model_->config;
  const auto defaults = config.defaultPositionRobotOrder();
  const auto kp = config.kpRobotOrder();
  const auto kd = config.kdRobotOrder();
  CommandState initial;
  for (std::size_t r = 0; r < rl_quadruped_controller::kPolicyJointCount; ++r)
  {
    initial.position[r] = static_cast<double>(defaults[r]);
    initial.kp[r] = static_cast<double>(kp[r]);
    initial.kd[r] = static_cast<double>(kd[r]);
  }
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_ = initial;
}
