//
// Policy model manifest + joint-order/action adapter for the RL controller.
//
// A model folder contains config.yaml plus the policy file(s). All per-joint
// values in config.yaml (joint_order, action clips, rl_kp/kd, hip indices,
// default_dof_pos) are expressed in the model's own joint order. The adapter
// maps model-order tensors to the controller's canonical robot joint order
// (see `joints` in robot_control.yaml), so policies from different training
// projects can be swapped without editing the controller.
//
// The number of joints is not fixed in code: it is the length of `joints` in
// the controller's initialization config, and every manifest must use the
// same `num_of_dofs`.
//

#ifndef RL_QUADRUPED_CONTROLLER__MODEL__POLICY_MODEL_CONFIG_H_
#define RL_QUADRUPED_CONTROLLER__MODEL__POLICY_MODEL_CONFIG_H_

#include <cstddef>
#include <string>
#include <vector>

namespace rl_quadruped_controller {
struct PolicyModelConfig {
    // Identity / files
    std::string id;          // model folder name, e.g. "walk_natural"
    std::string folder;      // absolute model folder
    std::string model_name;  // default policy filename from config.yaml
    std::string framework = "isaacgym";
    std::string inference_backend = "onnx";  // per-model override or controller default
    std::string inference_model;             // per-model override or controller default (empty = auto)
    std::string input_name = "observations";
    std::string output_name = "actions";

    // Observation layout (per frame; history concatenates the selected frames)
    int num_observations = 0;
    std::vector<std::string> observations;
    std::vector<int> observation_widths;  // per-term width, same order as observations
    std::vector<int> observations_history;
    // "time" = legacy whole-frame history (himloco); "term" = IsaacLab
    // history_order=term layout (getup: each term's history contiguous, ids as
    // listed; 0 = newest, so [4,3,2,1,0] emits oldest -> newest).
    std::string history_order = "time";
    int decimation = 1;
    int num_of_dofs = 0;
    double clip_obs = 100.0;
    double lin_vel_scale = 1.0;
    double ang_vel_scale = 1.0;
    double dof_pos_scale = 1.0;
    double dof_vel_scale = 1.0;
    std::vector<float> commands_scale;

    // Model-order joint layout: joint names/mapping, action post-processing and
    // per-joint gains/limits. `default_dof_pos` is always populated in model order.
    // `controller_joint_order` is the optional explicit controller/default order
    // (e.g. Go2 FL, FR, RL, RR per leg); `joint_order` is the training-side order.
    std::vector<std::string> controller_joint_order;
    std::vector<std::string> joint_order;
    std::vector<int> model_to_robot;
    std::vector<int> robot_to_model;
    std::vector<float> default_dof_pos;
    std::vector<float> rl_kp;
    std::vector<float> rl_kd;
    std::vector<float> clip_actions_lower;
    std::vector<float> clip_actions_upper;
    std::vector<float> torque_limits;
    double action_scale = 1.0;
    // First-order action-target EMA (SmoothJointPositionAction). 1.0 disables it.
    // At state entry the filter starts from the current joint positions.
    double action_ema_alpha = 1.0;
    double hip_scale_reduction = 1.0;
    std::vector<int> hip_scale_reduction_indices;

    // Optional stand_up skill handoff: after the policy has held a stable upright
    // orientation for stand_complete_hold_seconds, the STAND state may enter RL
    // (the main motion model) automatically. Disabled by default; only the trained getup policy
    // sets it. The training-side success gate also checks height/contacts, which
    // the current controller does not observe, so upright gravity is the
    // deployable subset of that gate.
    bool auto_stand_to_rl = false;
    double stand_complete_gravity_z = -0.90;
    double stand_complete_joint_error = 0.35;  // mean |q - default pose| in robot order
    double stand_complete_hold_seconds = 0.30;

    /// Parse and validate <model_dir>/config.yaml. `robot_joint_names` is the
    /// controller's `joints` list and defines num_of_dofs. `fallback_default_joint_position`
    /// is the controller's canonical-order pose (`stand_pos`), used when the model
    /// does not define its own `default_dof_pos`; it may be empty when every model
    /// manifest provides a default pose.
    static PolicyModelConfig load(const std::string& model_dir, const std::vector<std::string>& robot_joint_names, const std::vector<double>& fallback_default_joint_position,
                                  const std::string& default_inference_backend = "onnx", const std::string& default_inference_model = "");

    /// Number of frames concatenated by observations_history (1 when no history).
    [[nodiscard]] std::size_t historySteps() const;
    /// Total policy input width: num_observations * historySteps().
    [[nodiscard]] std::size_t modelInputSize() const;

    /// Map a per-joint vector between the model's order and robot order.
    [[nodiscard]] std::vector<float> toRobotOrder(const std::vector<float>& model_values) const;
    [[nodiscard]] std::vector<float> toModelOrder(const std::vector<float>& robot_values) const;

    /// Clip in model order and apply hip-scale reduction (returns model-order actions).
    [[nodiscard]] std::vector<float> clampAndApplyHipScale(const std::vector<float>& raw_actions) const;

    /// Convert sanitized model-order actions to robot-order position targets:
    /// target[r] = action_scale * action[m] + default_dof_pos[m], m = robot_to_model[r].
    [[nodiscard]] std::vector<float> targetPositionRobotOrder(const std::vector<float>& model_actions) const;

    /// Robot-order default position, kp and kd (mapped from model order).
    [[nodiscard]] std::vector<float> defaultPositionRobotOrder() const;
    [[nodiscard]] std::vector<float> kpRobotOrder() const;
    [[nodiscard]] std::vector<float> kdRobotOrder() const;
};

}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER__MODEL__POLICY_MODEL_CONFIG_H_
