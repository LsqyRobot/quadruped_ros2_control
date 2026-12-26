//
// Eager RL policy model registry implementation.
//

#include "rl_quadruped_controller/model/RLModelManager.h"

#include <algorithm>
#include <cctype>
#include <set>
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

std::string lowerCase(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}
}  // namespace

namespace rl_quadruped_controller
{
RLModelManager::RLModelManager(std::filesystem::path models_root,
                               std::vector<std::string> robot_joint_names,
                               std::vector<double> fallback_default_joint_position,
                               std::map<std::string, PolicyModelSlot> slots,
                               std::string default_backend,
                               std::string default_inference_model)
  : models_root_(std::filesystem::absolute(std::move(models_root)).lexically_normal()),
    robot_joint_names_(std::move(robot_joint_names)),
    fallback_default_joint_position_(std::move(fallback_default_joint_position)),
    default_backend_(std::move(default_backend)),
    default_inference_model_(std::move(default_inference_model)),
    slots_(std::move(slots))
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
  if (slots_.empty())
  {
    throw std::runtime_error("RLModelManager: no policy_models slots configured");
  }

  // Eager load: initialization either brings up every configured policy for
  // this controller, or fails fast before any state starts using a model.
  for (const auto& entry : slots_)
  {
    if (entry.first.empty())
    {
      throw std::runtime_error("RLModelManager: policy_models contains an empty slot name");
    }
    if (entry.second.folder.empty())
    {
      throw std::runtime_error(
        "RLModelManager: policy slot '" + entry.first + "' has an empty folder");
    }
    try
    {
      slot_models_[entry.first] = loadModel(entry.second.folder, entry.second);
    }
    catch (const std::exception& e)
    {
      throw std::runtime_error(
        "RLModelManager: failed to load policy slot '" + entry.first + "' (folder '" +
        entry.second.folder + "'): " + e.what());
    }
  }
}

bool RLModelManager::isAvailable(const std::string& model_id) const
{
  if (model_id.empty() || model_id.find('/') != std::string::npos ||
      model_id.find('\\') != std::string::npos || model_id == "." || model_id == "..")
  {
    return false;
  }
  std::error_code ec;
  return std::filesystem::exists(models_root_ / model_id / "config.yaml", ec);
}

std::vector<std::string> RLModelManager::availableModelsInternal() const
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
  return availableModelsInternal();
}

std::vector<std::string> RLModelManager::slots() const
{
  std::vector<std::string> names;
  names.reserve(slots_.size());
  for (const auto& entry : slots_)
  {
    names.push_back(entry.first);
  }
  return names;
}

std::vector<std::string> RLModelManager::loadedModels() const
{
  std::set<std::string> unique_folders;
  for (const auto& entry : slot_models_)
  {
    unique_folders.insert(entry.second->config.id);
  }
  return {unique_folders.begin(), unique_folders.end()};
}

std::shared_ptr<LoadedPolicyModel> RLModelManager::loadModel(
  const std::string& folder, const PolicyModelSlot& slot) const
{
  if (!isAvailable(folder))
  {
    throw std::runtime_error(
      "unknown RL model folder '" + folder + "'; available models: [" +
      joinNames(availableModelsInternal()) + "]");
  }

  const std::filesystem::path model_dir = models_root_ / folder;
  PolicyModelConfig config = PolicyModelConfig::load(
    model_dir.string(), robot_joint_names_, fallback_default_joint_position_,
    default_backend_, default_inference_model_);

  // robot_control.yaml's per-slot overrides take precedence over the manifest
  // (they are the user-facing "which file/backend should this FSM state load").
  if (!slot.inference_backend.empty())
  {
    config.inference_backend = lowerCase(slot.inference_backend);
  }
  if (!slot.inference_model.empty())
  {
    config.inference_model = slot.inference_model;
  }
  if (config.inference_backend.empty())
  {
    throw std::runtime_error("inference_backend must not be empty");
  }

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
  return loaded;
}

bool RLModelManager::hasSlot(const std::string& slot) const
{
  return slot_models_.find(slot) != slot_models_.end();
}

std::shared_ptr<const LoadedPolicyModel> RLModelManager::modelForSlot(
  const std::string& slot) const
{
  const auto it = slot_models_.find(slot);
  if (it == slot_models_.end())
  {
    throw std::runtime_error(
      "RLModelManager: no policy configured for FSM slot '" + slot + "'; configured slots: [" +
      joinNames(slots()) + "]");
  }
  return it->second;
}

}  // namespace rl_quadruped_controller
