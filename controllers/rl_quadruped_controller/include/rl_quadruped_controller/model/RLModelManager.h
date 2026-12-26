//
// RL policy model manager: discovers model folders, lazily loads backends, and
// supports safe runtime switching through a pending model request + apply at a
// safe point (the RL inference worker / state enter).
//
// Threading contract:
//   * requestSwitch / cancelPending / availableModels / activeModel / loadedModels
//     may be called from any thread.
//   * applyPending performs the (possibly slow) model load and swaps the active
//     shared_ptr while holding the manager mutex. Call it from the inference
//     worker thread (or any thread that is not concurrently using the model).
//   * activeModel() returns a shared_ptr snapshot; the caller can keep using it
//     even if a later switch replaces the active model.
//

#ifndef RL_QUADRUPED_CONTROLLER__MODEL__RL_MODEL_MANAGER_H_
#define RL_QUADRUPED_CONTROLLER__MODEL__RL_MODEL_MANAGER_H_

#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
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

class RLModelManager
{
public:
  RLModelManager(std::filesystem::path models_root,
                 std::vector<std::string> robot_joint_names,
                 std::vector<double> fallback_default_joint_position,
                 std::string default_backend = "torch",
                 std::string default_inference_model = "");

  /// Names of subdirectories under models_root containing a config.yaml, sorted.
  [[nodiscard]] std::vector<std::string> availableModels() const;

  /// Names currently loaded in the in-memory cache, sorted.
  [[nodiscard]] std::vector<std::string> loadedModels() const;

  /// Current active model (shared snapshot; may be null before activateNow).
  [[nodiscard]] std::shared_ptr<const LoadedPolicyModel> activeModel() const;
  [[nodiscard]] std::string activeModelName() const;

  /// Pending (requested but not yet activated) model name; empty if none.
  [[nodiscard]] std::string pendingModelName() const;
  [[nodiscard]] bool hasPending() const;

  /// Immediately load and activate `model_id` (used at startup). Throws on error.
  void activateNow(const std::string& model_id);

  /// Request a runtime switch. Does not load synchronously; the next
  /// applyPending() on the inference thread loads (if needed) and activates it.
  /// Throws std::runtime_error if `model_id` is not an available model.
  void requestSwitch(const std::string& model_id);

  void cancelPending();

  /// Load a model into cache without changing the active model. Throws on error.
  std::shared_ptr<const LoadedPolicyModel> preload(const std::string& model_id);

  /// Load and activate the pending model, if any. Returns true iff the active
  /// model changed. On failure keeps the old active model, clears pending and
  /// writes the error into *error (if non-null). Never throws for a pending load.
  bool applyPending(std::string* error = nullptr);

private:
  bool isAvailableUnlocked(const std::string& model_id) const;
  std::vector<std::string> availableModelsUnlocked() const;
  std::shared_ptr<LoadedPolicyModel> loadUnlocked(const std::string& model_id);

  std::filesystem::path models_root_;
  std::vector<std::string> robot_joint_names_;
  std::vector<double> fallback_default_joint_position_;
  std::string default_backend_;
  std::string default_inference_model_;

  mutable std::mutex mutex_;
  std::map<std::string, std::shared_ptr<LoadedPolicyModel>> loaded_;
  std::shared_ptr<LoadedPolicyModel> active_;
  std::string pending_;
};

}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER__MODEL__RL_MODEL_MANAGER_H_
