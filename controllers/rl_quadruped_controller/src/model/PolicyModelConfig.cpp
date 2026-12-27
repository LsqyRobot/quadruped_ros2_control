//
// Policy model manifest parser / joint-order adapter implementation.
//

#include "rl_quadruped_controller/model/PolicyModelConfig.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace {
template <typename T>
std::vector<T> readVector(const YAML::Node& node, const std::string& key) {
    if (!node || node.IsNull()) {
        throw std::runtime_error("missing config key '" + key + "'");
    }
    if (!node.IsSequence()) {
        throw std::runtime_error("config key '" + key + "' must be a sequence");
    }
    std::vector<T> values;
    values.reserve(node.size());
    for (const auto& item : node) {
        values.push_back(item.as<T>());
    }
    return values;
}

std::string readOptionalString(const YAML::Node& config, const char* key, const std::string& fallback) {
    if (!config[key] || config[key].IsNull()) {
        return fallback;
    }
    return config[key].as<std::string>();
}

bool robot_index_name_missing(const std::vector<std::string>& robot_joint_names, const std::string& name) {
    return std::find(robot_joint_names.begin(), robot_joint_names.end(), name) == robot_joint_names.end();
}

std::size_t observationWidth(const std::string& name, std::size_t num_dofs) {
    if (name == "commands" || name == "ang_vel" || name == "gravity_vec") {
        return 3;
    }
    if (name == "dof_pos" || name == "dof_vel" || name == "actions") {
        return num_dofs;
    }
    if (name == "lin_vel" || name == "base_lin_vel") {
        throw std::runtime_error("observation '" + name +
                                 "' needs a base linear velocity source, which is not "
                                 "available after the Estimator was removed; supported observations are "
                                 "commands, ang_vel, gravity_vec, dof_pos, dof_vel, actions");
    }
    throw std::runtime_error("unknown observation name '" + name + "'");
}

}  // namespace

namespace rl_quadruped_controller {
PolicyModelConfig PolicyModelConfig::load(const std::string& model_dir, const std::vector<std::string>& robot_joint_names, const std::vector<double>& fallback_default_joint_position,
                                          const std::string& default_inference_backend, const std::string& default_inference_model) {
    if (robot_joint_names.empty()) {
        throw std::runtime_error("PolicyModelConfig: robot_joint_names must not be empty");
    }
    const std::size_t num_robot_joints = robot_joint_names.size();
    if (!fallback_default_joint_position.empty() && fallback_default_joint_position.size() != num_robot_joints) {
        throw std::runtime_error("PolicyModelConfig: expected " + std::to_string(num_robot_joints) + " fallback default joint positions, got " +
                                 std::to_string(fallback_default_joint_position.size()));
    }

    PolicyModelConfig config;
    const std::filesystem::path folder = std::filesystem::absolute(model_dir).lexically_normal();
    config.id = folder.filename().string();
    config.folder = folder.string();
    const std::filesystem::path file = folder / "config.yaml";

    YAML::Node yaml;
    try {
        yaml = YAML::LoadFile(file.string());
    } catch (const YAML::Exception& e) {
        throw std::runtime_error("PolicyModelConfig[" + config.id + "]: cannot load '" + file.string() + "': " + e.what());
    }

    try {
        auto required = [&yaml](const char* key) -> YAML::Node {
            if (!yaml[key] || yaml[key].IsNull()) {
                throw std::runtime_error(std::string("missing config key '") + key + "'");
            }
            return yaml[key];
        };
        auto requiredString = [&](const char* key) { return required(key).as<std::string>(); };

        config.model_name = requiredString("model_name");
        if (config.model_name.empty()) {
            throw std::runtime_error("model_name must not be empty");
        }
        config.framework = readOptionalString(yaml, "framework", config.framework);
        config.input_name = readOptionalString(yaml, "input_name", config.input_name);
        config.output_name = readOptionalString(yaml, "output_name", config.output_name);
        if (config.input_name.empty() || config.output_name.empty()) {
            throw std::runtime_error("input_name/output_name must not be empty");
        }

        std::string backend = readOptionalString(yaml, "inference_backend", default_inference_backend);
        std::transform(backend.begin(), backend.end(), backend.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (backend.empty()) {
            throw std::runtime_error("inference_backend must not be empty");
        }
        config.inference_backend = backend;
        config.inference_model = readOptionalString(yaml, "inference_model", default_inference_model);

        config.num_of_dofs = required("num_of_dofs").as<int>();
        if (config.num_of_dofs <= 0) {
            throw std::runtime_error("num_of_dofs must be positive");
        }
        if (static_cast<std::size_t>(config.num_of_dofs) != num_robot_joints) {
            throw std::runtime_error("num_of_dofs=" + std::to_string(config.num_of_dofs) + " does not match the " + std::to_string(num_robot_joints) +
                                     " robot joints configured for this controller (`joints` in robot_control.yaml)");
        }
        const std::size_t dof_count = static_cast<std::size_t>(config.num_of_dofs);
        config.decimation = yaml["decimation"] ? yaml["decimation"].as<int>() : 1;

        config.observations = readVector<std::string>(required("observations"), "observations");
        if (config.observations.empty()) {
            throw std::runtime_error("observations must not be empty");
        }
        std::size_t perFrame = 0;
        config.observation_widths.clear();
        for (const auto& name : config.observations) {
            const std::size_t width = observationWidth(name, dof_count);
            config.observation_widths.push_back(static_cast<int>(width));
            perFrame += width;
        }
        config.num_observations = required("num_observations").as<int>();
        if (config.num_observations <= 0 || static_cast<std::size_t>(config.num_observations) != perFrame) {
            throw std::runtime_error("num_observations=" + std::to_string(config.num_observations) +
                                     " does not match "
                                     "observations list width " +
                                     std::to_string(perFrame));
        }

        if (yaml["observations_history"] && !yaml["observations_history"].IsNull()) {
            config.observations_history = readVector<int>(yaml["observations_history"], "observations_history");
        }
        config.history_order = readOptionalString(yaml, "history_order", "time");
        std::transform(config.history_order.begin(), config.history_order.end(), config.history_order.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (config.history_order != "time" && config.history_order != "term") {
            throw std::runtime_error("history_order must be 'time' (legacy) or 'term'");
        }
        if (config.history_order == "term" && config.observations_history.empty()) {
            throw std::runtime_error("history_order=term requires a non-empty observations_history list");
        }
        const std::size_t historySteps = config.observations_history.empty() ? 1 : config.observations_history.size();
        for (const int id : config.observations_history) {
            if (id < 0 || static_cast<std::size_t>(id) >= historySteps) {
                throw std::runtime_error("observations_history id " + std::to_string(id) + " outside [0, " + std::to_string(historySteps) + ")");
            }
        }

        // Controller/default order (documented in the manifest, usually FL, FR, RL,
        // RR per leg) and training-side order. Both are permutations of the robot
        // joints; the name-based mapping below remaps observations and actions.
        config.controller_joint_order =
            yaml["controller_joint_order"] && !yaml["controller_joint_order"].IsNull() ? readVector<std::string>(yaml["controller_joint_order"], "controller_joint_order") : robot_joint_names;
        if (config.controller_joint_order.size() != dof_count) {
            throw std::runtime_error("controller_joint_order must contain " + std::to_string(dof_count) + " names (the configured joints count), got " +
                                     std::to_string(config.controller_joint_order.size()));
        }
        {
            std::unordered_set<std::string> controller_seen;
            for (const auto& name : config.controller_joint_order) {
                if (robot_index_name_missing(robot_joint_names, name)) {
                    throw std::runtime_error("controller_joint_order contains unknown robot joint '" + name + "'");
                }
                if (!controller_seen.insert(name).second) {
                    throw std::runtime_error("controller_joint_order contains duplicate joint '" + name + "'");
                }
            }
        }

        // Joint order: policy tensors are in `joint_order`; controller commands are
        // always in robot joint order (`joints` in robot_control.yaml).
        config.joint_order = yaml["joint_order"] && !yaml["joint_order"].IsNull() ? readVector<std::string>(yaml["joint_order"], "joint_order") : robot_joint_names;
        if (config.joint_order.size() != dof_count) {
            throw std::runtime_error("joint_order must contain " + std::to_string(dof_count) + " names (the configured joints count), got " + std::to_string(config.joint_order.size()));
        }
        config.model_to_robot.assign(dof_count, -1);
        config.robot_to_model.assign(dof_count, -1);
        std::unordered_map<std::string, int> robot_index;
        for (std::size_t i = 0; i < robot_joint_names.size(); ++i) {
            robot_index.emplace(robot_joint_names[i], static_cast<int>(i));
        }
        std::unordered_set<std::string> seen;
        for (std::size_t model_idx = 0; model_idx < config.joint_order.size(); ++model_idx) {
            const auto& name = config.joint_order[model_idx];
            const auto it = robot_index.find(name);
            if (it == robot_index.end()) {
                throw std::runtime_error("joint_order contains unknown robot joint '" + name + "'");
            }
            if (!seen.insert(name).second) {
                throw std::runtime_error("joint_order contains duplicate joint '" + name + "'");
            }
            config.model_to_robot[model_idx] = it->second;
            config.robot_to_model[static_cast<std::size_t>(it->second)] = static_cast<int>(model_idx);
        }
        if (seen.size() != robot_joint_names.size()) {
            throw std::runtime_error("joint_order must be a permutation of the robot joints");
        }

        if (yaml["default_dof_pos"] && !yaml["default_dof_pos"].IsNull()) {
            const auto configured = readVector<float>(yaml["default_dof_pos"], "default_dof_pos");
            if (configured.size() != dof_count) {
                throw std::runtime_error("default_dof_pos must contain " + std::to_string(dof_count) + " values in joint_order order");
            }
            config.default_dof_pos = configured;
        } else {
            if (fallback_default_joint_position.empty()) {
                throw std::runtime_error(
                    "default_dof_pos is missing and robot_control.yaml has no `stand_pos` fallback "
                    "pose with one value per configured joint");
            }
            config.default_dof_pos.resize(dof_count);
            for (std::size_t m = 0; m < dof_count; ++m) {
                config.default_dof_pos[m] = static_cast<float>(fallback_default_joint_position[static_cast<std::size_t>(config.model_to_robot[m])]);
            }
        }

        config.clip_obs = required("clip_obs").as<double>();
        config.action_scale = required("action_scale").as<double>();
        config.hip_scale_reduction = required("hip_scale_reduction").as<double>();
        config.lin_vel_scale = required("lin_vel_scale").as<double>();
        config.ang_vel_scale = required("ang_vel_scale").as<double>();
        config.dof_pos_scale = required("dof_pos_scale").as<double>();
        config.dof_vel_scale = required("dof_vel_scale").as<double>();

        // Preserve the original v0.0.2 command-observation scaling.
        config.commands_scale = {
            static_cast<float>(config.lin_vel_scale),
            static_cast<float>(config.lin_vel_scale),
            static_cast<float>(config.ang_vel_scale),
        };

        config.rl_kp = readVector<float>(required("rl_kp"), "rl_kp");
        config.rl_kd = readVector<float>(required("rl_kd"), "rl_kd");
        if (config.rl_kp.size() != dof_count || config.rl_kd.size() != dof_count) {
            throw std::runtime_error("rl_kp and rl_kd must each have " + std::to_string(dof_count) + " values (the configured joints count) in joint_order order");
        }

        auto optionalVector = [&yaml](const char* key, std::vector<float>& out) {
            if (yaml[key] && !yaml[key].IsNull()) {
                out = readVector<float>(yaml[key], key);
            }
        };
        optionalVector("clip_actions_lower", config.clip_actions_lower);
        optionalVector("clip_actions_upper", config.clip_actions_upper);
        optionalVector("torque_limits", config.torque_limits);
        for (const auto* values : {&config.clip_actions_lower, &config.clip_actions_upper, &config.torque_limits}) {
            if (!values->empty() && values->size() != dof_count) {
                throw std::runtime_error("clip_actions_lower/upper and torque_limits must have " + std::to_string(dof_count) + " values (the configured joints count) when set");
            }
        }

        if (yaml["hip_scale_reduction_indices"] && !yaml["hip_scale_reduction_indices"].IsNull()) {
            config.hip_scale_reduction_indices = readVector<int>(yaml["hip_scale_reduction_indices"], "hip_scale_reduction_indices");
            for (const int index : config.hip_scale_reduction_indices) {
                if (index < 0 || index >= static_cast<int>(dof_count)) {
                    throw std::runtime_error("hip_scale_reduction_indices entry " + std::to_string(index) + " outside [0, " + std::to_string(dof_count) + ") (indices are in joint_order order)");
                }
            }
        }
        if (yaml["action_ema_alpha"] && !yaml["action_ema_alpha"].IsNull()) {
            config.action_ema_alpha = yaml["action_ema_alpha"].as<double>();
            if (config.action_ema_alpha <= 0.0 || config.action_ema_alpha > 1.0) {
                throw std::runtime_error("action_ema_alpha must be in (0, 1]");
            }
        }
        if (yaml["auto_stand_to_rl"] && !yaml["auto_stand_to_rl"].IsNull()) {
            config.auto_stand_to_rl = yaml["auto_stand_to_rl"].as<bool>();
        }
        if (yaml["stand_complete_gravity_z"] && !yaml["stand_complete_gravity_z"].IsNull()) {
            config.stand_complete_gravity_z = yaml["stand_complete_gravity_z"].as<double>();
        }
        if (yaml["stand_complete_joint_error"] && !yaml["stand_complete_joint_error"].IsNull()) {
            config.stand_complete_joint_error = yaml["stand_complete_joint_error"].as<double>();
            if (config.stand_complete_joint_error < 0.0) {
                throw std::runtime_error("stand_complete_joint_error must be >= 0");
            }
        }
        if (yaml["stand_complete_hold_seconds"] && !yaml["stand_complete_hold_seconds"].IsNull()) {
            config.stand_complete_hold_seconds = yaml["stand_complete_hold_seconds"].as<double>();
            if (config.stand_complete_hold_seconds < 0.0) {
                throw std::runtime_error("stand_complete_hold_seconds must be >= 0");
            }
        }
    } catch (const std::exception& e) {
        throw std::runtime_error("PolicyModelConfig[" + config.id + "]: invalid '" + file.string() + "': " + e.what());
    }

    return config;
}

std::size_t PolicyModelConfig::historySteps() const { return observations_history.empty() ? 1 : observations_history.size(); }

std::size_t PolicyModelConfig::modelInputSize() const { return static_cast<std::size_t>(num_observations) * historySteps(); }

std::vector<float> PolicyModelConfig::toRobotOrder(const std::vector<float>& model_values) const {
    if (model_values.size() != model_to_robot.size()) {
        throw std::runtime_error("PolicyModelConfig: toRobotOrder expected " + std::to_string(model_to_robot.size()) + " values, got " + std::to_string(model_values.size()));
    }
    std::vector<float> robot_values(model_to_robot.size());
    for (std::size_t m = 0; m < model_to_robot.size(); ++m) {
        robot_values[static_cast<std::size_t>(model_to_robot[m])] = model_values[m];
    }
    return robot_values;
}

std::vector<float> PolicyModelConfig::toModelOrder(const std::vector<float>& robot_values) const {
    if (robot_values.size() != model_to_robot.size()) {
        throw std::runtime_error("PolicyModelConfig: toModelOrder expected " + std::to_string(model_to_robot.size()) + " values, got " + std::to_string(robot_values.size()));
    }
    std::vector<float> model_values(model_to_robot.size());
    for (std::size_t m = 0; m < model_to_robot.size(); ++m) {
        model_values[m] = robot_values[static_cast<std::size_t>(model_to_robot[m])];
    }
    return model_values;
}

std::vector<float> PolicyModelConfig::clampAndApplyHipScale(const std::vector<float>& raw_actions) const {
    if (raw_actions.size() != model_to_robot.size()) {
        throw std::runtime_error("PolicyModelConfig: clampAndApplyHipScale expected " + std::to_string(model_to_robot.size()) + " actions, got " + std::to_string(raw_actions.size()));
    }
    std::vector<float> actions = raw_actions;
    if (clip_actions_lower.size() == actions.size()) {
        for (std::size_t i = 0; i < actions.size(); ++i) {
            actions[i] = std::max(actions[i], clip_actions_lower[i]);
        }
    }
    if (clip_actions_upper.size() == actions.size()) {
        for (std::size_t i = 0; i < actions.size(); ++i) {
            actions[i] = std::min(actions[i], clip_actions_upper[i]);
        }
    }
    for (const int index : hip_scale_reduction_indices) {
        actions[static_cast<std::size_t>(index)] *= static_cast<float>(hip_scale_reduction);
    }
    return actions;
}

std::vector<float> PolicyModelConfig::targetPositionRobotOrder(const std::vector<float>& model_actions) const {
    if (model_actions.size() != robot_to_model.size()) {
        throw std::runtime_error("PolicyModelConfig: targetPositionRobotOrder expected " + std::to_string(robot_to_model.size()) + " actions, got " + std::to_string(model_actions.size()));
    }
    std::vector<float> targets(robot_to_model.size());
    for (std::size_t r = 0; r < robot_to_model.size(); ++r) {
        const std::size_t m = static_cast<std::size_t>(robot_to_model[r]);
        targets[r] = static_cast<float>(action_scale) * model_actions[m] + default_dof_pos[m];
    }
    return targets;
}

std::vector<float> PolicyModelConfig::defaultPositionRobotOrder() const { return toRobotOrder(default_dof_pos); }

std::vector<float> PolicyModelConfig::kpRobotOrder() const {
    if (rl_kp.size() != robot_to_model.size()) {
        throw std::runtime_error("PolicyModelConfig: rl_kp size does not match the joint count");
    }
    std::vector<float> kp(robot_to_model.size());
    for (std::size_t r = 0; r < robot_to_model.size(); ++r) {
        kp[r] = rl_kp[static_cast<std::size_t>(robot_to_model[r])];
    }
    return kp;
}

std::vector<float> PolicyModelConfig::kdRobotOrder() const {
    if (rl_kd.size() != robot_to_model.size()) {
        throw std::runtime_error("PolicyModelConfig: rl_kd size does not match the joint count");
    }
    std::vector<float> kd(robot_to_model.size());
    for (std::size_t r = 0; r < robot_to_model.size(); ++r) {
        kd[r] = rl_kd[static_cast<std::size_t>(robot_to_model[r])];
    }
    return kd;
}

}  // namespace rl_quadruped_controller
