//
// RL policy model registry: eager-loads every FSM policy slot configured in
// robot_control.yaml once at controller initialization. FSM states bind their
// policy by slot (e.g. StateRL -> "rl"); switching policy is therefore part of
// the FSM transition rather than a runtime topic.
//
// Threading contract: the manager is immutable after construction. All models
// configured in `slots` are loaded in the constructor; modelForSlot() returns
// a shared_ptr snapshot that stays valid as long as the caller holds it.
//

#ifndef RL_QUADRUPED_CONTROLLER__MODEL__RL_MODEL_MANAGER_H_
#define RL_QUADRUPED_CONTROLLER__MODEL__RL_MODEL_MANAGER_H_

#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rl_inference/inference_backend.hpp>

#include "rl_quadruped_controller/model/PolicyModelConfig.h"

namespace rl_quadruped_controller
{
struct LoadedPolicyModel
{
  PolicyModelConfig config;
  std::string backend_name;
  std::string model_file;  // absolute path actually loaded
  std::shared_ptr<rl_inference::InferenceBackend> backend;
};

/// One entry of robot_control.yaml's `policy_models.<slot>` map.
/// Empty overrides fall back to the model manifest / controller default.
struct PolicyModelSlot
{
  std::string folder;
  std::string inference_backend;  // optional per-slot override (torch/onnx/mnn)
  std::string inference_model;    // optional per-slot file override (empty = manifest/auto)
};

class RLModelManager
{
public:
  /// Construct and eagerly load all configured slots. Throws std::runtime_error
  /// (with slot/folder/backend context) if any configured model fails to load.
  /// `slots` maps FSM slot names to model folders, e.g. {"rl": {"himloco", ...}}.
  RLModelManager(std::filesystem::path models_root,
                 std::vector<std::string> robot_joint_names,
                 std::vector<double> fallback_default_joint_position,
                 std::map<std::string, PolicyModelSlot> slots,
                 std::string default_backend = "torch",
                 std::string default_inference_model = "");

  /// Names of subdirectories under models_root containing a config.yaml, sorted.
  [[nodiscard]] std::vector<std::string> availableModels() const;

  /// Configured FSM slot names, sorted.
  [[nodiscard]] std::vector<std::string> slots() const;

  /// Unique model folder names loaded into memory, sorted.
  [[nodiscard]] std::vector<std::string> loadedModels() const;

  /// Whether an FSM slot (e.g. "rl", "stand", "down") was configured/loaded.
  [[nodiscard]] bool hasSlot(const std::string& slot) const;

  /// Return the policy bound to an FSM slot (e.g. "rl"). Throws for unknown slot.
  [[nodiscard]] std::shared_ptr<const LoadedPolicyModel> modelForSlot(
    const std::string& slot) const;

private:
  bool isAvailable(const std::string& model_id) const;
  std::vector<std::string> availableModelsInternal() const;
  std::shared_ptr<LoadedPolicyModel> loadModel(const std::string& folder,
                                               const PolicyModelSlot& slot) const;

  std::filesystem::path models_root_;
  std::vector<std::string> robot_joint_names_;
  std::vector<double> fallback_default_joint_position_;
  std::string default_backend_;
  std::string default_inference_model_;
  std::map<std::string, PolicyModelSlot> slots_;
  std::map<std::string, std::shared_ptr<LoadedPolicyModel>> slot_models_;
};

}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER__MODEL__RL_MODEL_MANAGER_H_
