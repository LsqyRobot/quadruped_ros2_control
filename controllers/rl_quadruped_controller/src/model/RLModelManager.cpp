//
// RL policy model manager implementation.
//

#include "rl_quadruped_controller/model/RLModelManager.h"

#include <algorithm>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace
{
std::string joinNames(const std::vector<std::string>& names)
{
  std::ostringstream stream;
  for (std::size_t i = 0; i < names.size(); ++i)
  {
    if (i != 0) stream << ", ";
    stream << names[i];
  }
  return stream.str();
}
}  // namespace

namespace rl_quadruped_controller
{
RLModelManager::RLModelManager(std::filesystem::path models_root,
                               std::vector<std::string> robot_joint_names,
                               std::vector<double> fallback_default_joint_position,
                               std::string default_backend,
                               std::string default_inference_model)
  : models_root_(std::filesystem::absolute(std::move(models_root)).lexically_normal()),
    robot_joint_names_(std::move(robot_joint_names)),
    fallback_default_joint_position_(std::move(fallback_default_joint_position)),
    default_backend_(std::move(default_backend)),
    default_inference_model_(std::move(default_inference_model))
{
  if (robot_joint_names_.size() != kPolicyJointCount)
  {
    throw std::runtime_error("RLModelManager: expected 12 robot joint names");
  }
  if (fallback_default_joint_position_.size() != kPolicyJointCount)
  {
    throw std::runtime_error("RLModelManager: expected 12 fallback default joint positions");
  }
  if (!std::filesystem::is_directory(models_root_))
  {
    throw std::runtime_error(
      "RLModelManager: model root directory does not exist: " + models_root_.string());
  }
}

std::vector<std::string> RLModelManager::availableModelsUnlocked() const
{
  std::vector<std::string> names;
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator(models_root_, ec))
  {
    if (ec)
    {
      break;
    }
    if (!entry.is_directory(ec))
    {
      continue;
    }
    if (std::filesystem::exists(entry.path() / "config.yaml", ec))
    {
      names.push_back(entry.path().filename().string());
    }
  }
  std::sort(names.begin(), names.end());
  return names;
}

std::vector<std::string> RLModelManager::availableModels() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return availableModelsUnlocked();
}

bool RLModelManager::isAvailableUnlocked(const std::string& model_id) const
{
  if (model_id.empty() || model_id.find('/') != std::string::npos ||
      model_id.find('\\') != std::string::npos || model_id == "." || model_id == "..")
  {
    return false;
  }
  std::error_code ec;
  return std::filesystem::exists(models_root_ / model_id / "config.yaml", ec);
}

std::shared_ptr<LoadedPolicyModel> RLModelManager::loadUnlocked(const std::string& model_id)
{
  const auto cached = loaded_.find(model_id);
  if (cached != loaded_.end())
  {
    return cached->second;
  }
  if (!isAvailableUnlocked(model_id))
  {
    throw std::runtime_error(
      "RLModelManager: unknown RL model '" + model_id + "'; available models: [" +
      joinNames(availableModelsUnlocked()) + "]");
  }

  const std::filesystem::path model_dir = models_root_ / model_id;
  try
  {
    PolicyModelConfig config = PolicyModelConfig::load(
      model_dir.string(), robot_joint_names_, fallback_default_joint_position_,
      default_backend_, default_inference_model_);

    const std::string backend_name = config.inference_backend;
    std::string model_file = config.inference_model;
    if (model_file.empty())
    {
      const std::string& configured_name = config.model_name;
      const std::string backend_suffix = "." + backend_name;
      const auto dot = configured_name.find_last_of('.');
      const auto slash = configured_name.find_last_of("/\\");
      const bool has_extension =
        dot != std::string::npos && (slash == std::string::npos || dot > slash);
      const bool already_backend_file =
        has_extension && configured_name.substr(dot) == backend_suffix;
      if (backend_name == "torch" || already_backend_file)
      {
        model_file = configured_name;
      }
      else
      {
        const std::string converted =
          (has_extension ? configured_name.substr(0, dot) : configured_name) + backend_suffix;
        std::error_code ec;
        if (!std::filesystem::exists(model_dir / converted, ec))
        {
          throw std::runtime_error(
            "inference_model is empty and converted policy '" + converted +
            "' was not found for backend '" + backend_name +
            "'; convert the .pt policy or set inference_model explicitly");
        }
        model_file = converted;
      }
    }

    const std::filesystem::path model_path = model_dir / model_file;
    std::error_code ec;
    if (!std::filesystem::exists(model_path, ec))
    {
      throw std::runtime_error("policy file does not exist: " + model_path.string());
    }

    auto loaded = std::make_shared<LoadedPolicyModel>();
    loaded->config = std::move(config);
    loaded->backend_name = backend_name;
    loaded->model_file = model_path.string();
    loaded->backend = rl_inference::createInferenceBackend(backend_name);
    loaded->backend->load(loaded->model_file);
    loaded_[model_id] = loaded;
    return loaded;
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error(
      "RLModelManager: failed to load model '" + model_id + "': " + e.what());
  }
}

std::vector<std::string> RLModelManager::loadedModels() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> names;
  names.reserve(loaded_.size());
  for (const auto& entry : loaded_)
  {
    names.push_back(entry.first);
  }
  return names;
}

std::shared_ptr<const LoadedPolicyModel> RLModelManager::activeModel() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_;
}

std::string RLModelManager::activeModelName() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return active_ ? active_->config.id : std::string{};
}

std::string RLModelManager::pendingModelName() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_;
}

bool RLModelManager::hasPending() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !pending_.empty();
}

void RLModelManager::activateNow(const std::string& model_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto model = loadUnlocked(model_id);
  active_ = std::move(model);
  pending_.clear();
}

void RLModelManager::requestSwitch(const std::string& model_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!isAvailableUnlocked(model_id))
  {
    throw std::runtime_error(
      "RLModelManager: unknown RL model '" + model_id + "'; available models: [" +
      joinNames(availableModelsUnlocked()) + "]");
  }
  if (active_ && active_->config.id == model_id)
  {
    pending_.clear();
    return;
  }
  pending_ = model_id;
}

void RLModelManager::cancelPending()
{
  std::lock_guard<std::mutex> lock(mutex_);
  pending_.clear();
}

std::shared_ptr<const LoadedPolicyModel> RLModelManager::preload(const std::string& model_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return loadUnlocked(model_id);
}

bool RLModelManager::applyPending(std::string* error)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (pending_.empty())
  {
    return false;
  }
  const std::string model_id = pending_;
  if (active_ && active_->config.id == model_id)
  {
    pending_.clear();
    return false;
  }
  try
  {
    auto model = loadUnlocked(model_id);
    active_ = std::move(model);
    pending_.clear();
    return true;
  }
  catch (const std::exception& e)
  {
    if (error)
    {
      *error = e.what();
    }
    pending_.clear();
    return false;
  }
}

}  // namespace rl_quadruped_controller
