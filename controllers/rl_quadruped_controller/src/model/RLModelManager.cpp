//
// Eager RL policy model registry implementation.
//

#include "rl_quadruped_controller/model/RLModelManager.h"

#include <algorithm>
#include <cctype>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace {
std::string joinNames(const std::vector<std::string>& names) {
    std::ostringstream stream;
    for (std::size_t i = 0; i < names.size(); ++i) {
        if (i != 0) stream << ", ";
        stream << names[i];
    }
    return stream.str();
}

std::string lowerCase(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

// YAML may spell the Torch backend as "torch" or "pytorch"; its asset directory
// is always config/pytorch/ (the other dirs are config/onnx/ and config/mnn/).
std::string normalizeBackend(std::string value) {
    value = lowerCase(std::move(value));
    if (value == "pytorch" || value == "torchscript" || value == "libtorch") {
        return "torch";
    }
    return value;
}

std::string assetDirectory(const std::string& backend) { return backend == "torch" ? "pytorch" : backend; }

bool safeModelFolder(const std::string& folder) { return !folder.empty() && folder != "." && folder != ".." && folder.find('/') == std::string::npos && folder.find('\\') == std::string::npos; }

bool hasModelConfig(const std::filesystem::path& dir) {
    std::error_code ec;
    return std::filesystem::is_directory(dir, ec) && std::filesystem::exists(dir / "config.yaml", ec);
}

// Resolve <root>/config/<backend-dir>/<folder>, with config/<backend>/ and the
// legacy flat config/<folder> accepted as compatibility fallbacks.
std::optional<std::filesystem::path> resolveModelDir(const std::filesystem::path& root, const std::string& folder, const std::string& backend) {
    if (!safeModelFolder(folder)) {
        return std::nullopt;
    }
    std::vector<std::string> dirs{assetDirectory(backend)};
    if (dirs.front() != backend) {
        dirs.push_back(backend);
    }
    for (const auto& dir : dirs) {
        const auto candidate = root / dir / folder;
        if (hasModelConfig(candidate)) {
            return candidate;
        }
    }
    const auto legacy = root / folder;
    if (hasModelConfig(legacy)) {
        return legacy;
    }
    return std::nullopt;
}

std::vector<std::string> availableModelsForBackend(const std::filesystem::path& root, const std::string& backend) {
    std::set<std::string> names;
    std::vector<std::string> dirs{assetDirectory(backend)};
    if (dirs.front() != backend) {
        dirs.push_back(backend);
    }
    for (const auto& dir : dirs) {
        std::error_code ec;
        for (const auto& entry : std::filesystem::directory_iterator(root / dir, ec)) {
            if (ec) {
                break;
            }
            if (entry.is_directory(ec) && hasModelConfig(entry.path())) {
                names.insert(entry.path().filename().string());
            }
        }
    }
    return {names.begin(), names.end()};
}
}  // namespace

namespace rl_quadruped_controller {
RLModelManager::RLModelManager(std::filesystem::path models_root, std::vector<std::string> robot_joint_names, std::vector<double> fallback_default_joint_position,
                               std::map<std::string, PolicyModelSlot> slots, std::string default_backend, std::string default_inference_model)
    : models_root_(std::filesystem::absolute(std::move(models_root)).lexically_normal()), robot_joint_names_(std::move(robot_joint_names)),
      fallback_default_joint_position_(std::move(fallback_default_joint_position)), default_backend_(normalizeBackend(std::move(default_backend))),
      default_inference_model_(std::move(default_inference_model)), slots_(std::move(slots)) {
    if (robot_joint_names_.empty()) {
        throw std::runtime_error("RLModelManager: at least one robot joint name is required");
    }
    if (!fallback_default_joint_position_.empty() && fallback_default_joint_position_.size() != robot_joint_names_.size()) {
        throw std::runtime_error(
            "RLModelManager: fallback default joint positions must contain one value per "
            "configured robot joint");
    }
    if (!std::filesystem::is_directory(models_root_)) {
        throw std::runtime_error("RLModelManager: model root directory does not exist: " + models_root_.string());
    }
    if (slots_.empty()) {
        throw std::runtime_error("RLModelManager: no policy_models slots configured");
    }

    // Eager load: initialization either brings up every configured policy for
    // this controller, or fails fast before any state starts using a model.
    for (const auto& entry : slots_) {
        if (entry.first.empty()) {
            throw std::runtime_error("RLModelManager: policy_models contains an empty slot name");
        }
        if (entry.second.folder.empty()) {
            throw std::runtime_error("RLModelManager: policy slot '" + entry.first + "' has an empty folder");
        }
        try {
            slot_models_[entry.first] = loadModel(entry.second.folder, entry.second);
        } catch (const std::exception& e) {
            throw std::runtime_error("RLModelManager: failed to load policy slot '" + entry.first + "' (folder '" + entry.second.folder + "'): " + e.what());
        }
    }
}

std::vector<std::string> RLModelManager::availableModelsInternal() const {
    // Model folders live under config/onnx/, config/pytorch/ and config/mnn/.
    // Also include legacy flat config/<model>/ directories for old descriptions.
    std::set<std::string> names;
    static const std::vector<std::string> backend_dirs = {"onnx", "pytorch", "mnn", "torch"};
    for (const auto& backend_dir : backend_dirs) {
        const auto found = availableModelsForBackend(models_root_, backend_dir == "pytorch" ? "torch" : backend_dir);
        names.insert(found.begin(), found.end());
    }
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(models_root_, ec)) {
        if (ec) {
            break;
        }
        if (entry.is_directory(ec) && hasModelConfig(entry.path())) {
            const auto name = entry.path().filename().string();
            if (std::find(backend_dirs.begin(), backend_dirs.end(), name) == backend_dirs.end()) {
                names.insert(name);
            }
        }
    }
    return {names.begin(), names.end()};
}

std::vector<std::string> RLModelManager::availableModels() const { return availableModelsInternal(); }

std::vector<std::string> RLModelManager::slots() const {
    std::vector<std::string> names;
    names.reserve(slots_.size());
    for (const auto& entry : slots_) {
        names.push_back(entry.first);
    }
    return names;
}

std::vector<std::string> RLModelManager::loadedModels() const {
    std::set<std::string> unique_folders;
    for (const auto& entry : slot_models_) {
        unique_folders.insert(entry.second->config.id);
    }
    return {unique_folders.begin(), unique_folders.end()};
}

std::shared_ptr<LoadedPolicyModel> RLModelManager::loadModel(const std::string& folder, const PolicyModelSlot& slot) const {
    const std::string slot_backend = normalizeBackend(slot.inference_backend);
    const std::string selected_backend = slot_backend.empty() ? default_backend_ : slot_backend;
    if (selected_backend.empty()) {
        throw std::runtime_error("inference_backend must not be empty");
    }
    auto resolveError = [&](const std::string& backend) {
        return "unknown RL model folder '" + folder + "' for backend '" + backend + "' (expected config/" + assetDirectory(backend) + "/" + folder + "/config.yaml); available models: [" +
               joinNames(availableModelsForBackend(models_root_, backend)) + "]";
    };

    auto model_dir = resolveModelDir(models_root_, folder, selected_backend);
    if (!model_dir) {
        throw std::runtime_error(resolveError(selected_backend));
    }
    std::string backend_name = selected_backend;
    PolicyModelConfig config = PolicyModelConfig::load(model_dir->string(), robot_joint_names_, fallback_default_joint_position_, backend_name, default_inference_model_);

    // A model manifest may name its backend too. Only honour that when there is
    // no per-slot override; then resolve the folder from that backend's directory.
    if (slot_backend.empty()) {
        const std::string manifest_backend = normalizeBackend(config.inference_backend);
        if (!manifest_backend.empty() && manifest_backend != backend_name) {
            auto manifest_dir = resolveModelDir(models_root_, folder, manifest_backend);
            if (!manifest_dir) {
                throw std::runtime_error("model manifest for '" + folder + "' selects backend '" + manifest_backend + "' but config/" + assetDirectory(manifest_backend) + "/" + folder +
                                         "/config.yaml was not found");
            }
            model_dir = manifest_dir;
            backend_name = manifest_backend;
            config = PolicyModelConfig::load(model_dir->string(), robot_joint_names_, fallback_default_joint_position_, backend_name, default_inference_model_);
        }
    }
    config.inference_backend = backend_name;
    if (!slot.inference_model.empty()) {
        config.inference_model = slot.inference_model;
    }

    // Resolve the actual weight file inside the selected backend directory.
    std::string model_file = config.inference_model;
    if (model_file.empty()) {
        const std::string& configured_name = config.model_name;
        const std::string backend_suffix = "." + backend_name;
        const auto dot = configured_name.find_last_of('.');
        const auto slash = configured_name.find_last_of("/\\");
        const bool has_extension = dot != std::string::npos && (slash == std::string::npos || dot > slash);
        const bool already_backend_file = has_extension && configured_name.substr(dot) == backend_suffix;
        if (backend_name == "torch" || already_backend_file) {
            model_file = configured_name;
        } else {
            const std::string converted = (has_extension ? configured_name.substr(0, dot) : configured_name) + backend_suffix;
            std::error_code ec;
            if (!std::filesystem::exists(*model_dir / converted, ec)) {
                throw std::runtime_error("inference_model is empty and converted policy '" + converted + "' was not found in config/" + assetDirectory(backend_name) + "/" + folder + " for backend '" +
                                         backend_name + "'; convert the .pt policy or set inference_model explicitly");
            }
            model_file = converted;
        }
    }

    const std::filesystem::path model_path = *model_dir / model_file;
    std::error_code ec;
    if (!std::filesystem::exists(model_path, ec)) {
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

bool RLModelManager::hasSlot(const std::string& slot) const { return slot_models_.find(slot) != slot_models_.end(); }

std::shared_ptr<const LoadedPolicyModel> RLModelManager::modelForSlot(const std::string& slot) const {
    const auto it = slot_models_.find(slot);
    if (it == slot_models_.end()) {
        throw std::runtime_error("RLModelManager: no policy configured for FSM slot '" + slot + "'; configured slots: [" + joinNames(slots()) + "]");
    }
    return it->second;
}

}  // namespace rl_quadruped_controller
