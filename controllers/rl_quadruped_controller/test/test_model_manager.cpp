// Tests for the RL policy manifest / model manager / joint-order adapter.
#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <rl_inference/inference_backend.hpp>

#include "rl_quadruped_controller/model/PolicyModelConfig.h"
#include "rl_quadruped_controller/model/RLModelManager.h"

namespace
{
using rl_quadruped_controller::kPolicyJointCount;
using rl_quadruped_controller::LoadedPolicyModel;
using rl_quadruped_controller::PolicyModelConfig;
using rl_quadruped_controller::RLModelManager;

const std::vector<std::string> kRobotJoints = {
  "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
};

const std::vector<double> kStandPos = {
  0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 0.8, -1.5,
};

std::filesystem::path modelRoot()
{
  return std::filesystem::path(ament_index_cpp::get_package_share_directory("go2_description")) / "config";
}

std::filesystem::path makeTempModelDir(const std::string& name, const std::string& config_yaml)
{
  const auto dir = std::filesystem::temp_directory_path() / ("rl_model_manager_" + name);
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  std::ofstream out(dir / "config.yaml");
  out << config_yaml;
  out.close();
  return dir;
}

TEST(PolicyModelConfig, LoadsHimlocoDefaults)
{
  const auto config = PolicyModelConfig::load(
    (modelRoot() / "onnx" / "himloco").string(), kRobotJoints, kStandPos);
  EXPECT_EQ(config.id, "himloco");
  EXPECT_EQ(config.model_name, "himloco.pt");
  EXPECT_EQ(config.inference_backend, "onnx");
  EXPECT_EQ(config.num_observations, 45);
  EXPECT_EQ(config.historySteps(), 6u);
  EXPECT_EQ(config.modelInputSize(), 270u);
  EXPECT_EQ(config.input_name, "observations");
  EXPECT_EQ(config.output_name, "actions");
  EXPECT_EQ(config.joint_order, kRobotJoints);
  for (std::size_t i = 0; i < kPolicyJointCount; ++i)
  {
    EXPECT_EQ(config.model_to_robot[i], static_cast<int>(i));
    EXPECT_EQ(config.robot_to_model[i], static_cast<int>(i));
    EXPECT_NEAR(config.default_dof_pos[i], static_cast<float>(kStandPos[i]), 1e-6f);
    EXPECT_NEAR(config.defaultPositionRobotOrder()[i], static_cast<float>(kStandPos[i]), 1e-6f);
  }
}

TEST(PolicyModelConfig, AppliesManifestJointOrderToObservationsAndActions)
{
  // Model order: FR, RL, RR, FL (each leg 3 joints). Robot order is FL, FR, RL, RR.
  const std::string yaml =
    R"(model_name: "synthetic.pt"
framework: "isaacgym"
num_observations: 27
observations: [commands, dof_pos, actions]
num_of_dofs: 12
clip_obs: 100.0
action_scale: 0.5
hip_scale_reduction: 0.8
hip_scale_reduction_indices: [0, 3]
lin_vel_scale: 2.0
ang_vel_scale: 0.25
dof_pos_scale: 1.0
dof_vel_scale: 0.05
default_dof_pos: [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1]
rl_kp: [10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21]
rl_kd: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
clip_actions_lower: [-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1]
clip_actions_upper: [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1]
joint_order: [FR_hip_joint, FR_thigh_joint, FR_calf_joint, RL_hip_joint, RL_thigh_joint, RL_calf_joint, RR_hip_joint, RR_thigh_joint, RR_calf_joint, FL_hip_joint, FL_thigh_joint, FL_calf_joint]
)";
  const auto dir = makeTempModelDir("joint_order", yaml);
  const auto config = PolicyModelConfig::load(dir.string(), kRobotJoints, kStandPos);
  EXPECT_EQ(config.id, dir.filename().string());
  EXPECT_EQ(config.historySteps(), 1u);
  EXPECT_EQ(config.modelInputSize(), 27u);

  // model index 0 = robot index 3 (FR hip), ..., model index 9 = robot index 0 (FL hip).
  EXPECT_EQ(config.model_to_robot[0], 3);
  EXPECT_EQ(config.model_to_robot[11], 2);
  EXPECT_EQ(config.robot_to_model[0], 9);
  EXPECT_EQ(config.robot_to_model[3], 0);

  std::array<float, kPolicyJointCount> values{};
  for (std::size_t i = 0; i < values.size(); ++i) values[i] = static_cast<float>(i);
  const auto robot_order = config.toRobotOrder(values);
  for (std::size_t m = 0; m < kPolicyJointCount; ++m)
  {
    EXPECT_FLOAT_EQ(robot_order[static_cast<std::size_t>(config.model_to_robot[m])], values[m]);
  }
  const auto roundtrip = config.toModelOrder(robot_order);
  EXPECT_EQ(roundtrip, values);

  // Action clip/hip scale are processed in model order: indices 0 and 3 are hips.
  std::array<float, kPolicyJointCount> raw{};
  raw.fill(2.0f);
  raw[3] = -2.0f;
  const auto processed = config.clampAndApplyHipScale(raw);
  EXPECT_FLOAT_EQ(processed[0], 0.8f);
  EXPECT_FLOAT_EQ(processed[1], 1.0f);
  EXPECT_FLOAT_EQ(processed[3], -0.8f);

  const auto targets = config.targetPositionRobotOrder(processed);
  for (std::size_t r = 0; r < kPolicyJointCount; ++r)
  {
    const std::size_t m = static_cast<std::size_t>(config.robot_to_model[r]);
    const float expected = 0.5f * processed[m] + static_cast<float>(m) * 0.1f;
    EXPECT_NEAR(targets[r], expected, 1e-6f);
  }

  const auto kp = config.kpRobotOrder();
  const auto kd = config.kdRobotOrder();
  for (std::size_t r = 0; r < kPolicyJointCount; ++r)
  {
    const std::size_t m = static_cast<std::size_t>(config.robot_to_model[r]);
    EXPECT_FLOAT_EQ(kp[r], 10.0f + static_cast<float>(m));
    EXPECT_FLOAT_EQ(kd[r], 1.0f + static_cast<float>(m));
  }

  // defaultPositionRobotOrder is the model default mapped into robot order.
  const auto default_robot = config.defaultPositionRobotOrder();
  EXPECT_FLOAT_EQ(default_robot[0], 0.9f);   // FL hip = model index 9
  EXPECT_FLOAT_EQ(default_robot[3], 0.0f);   // FR hip = model index 0
  EXPECT_FLOAT_EQ(default_robot[11], 0.8f);  // RR calf = model index 8

  std::filesystem::remove_all(dir);
}

TEST(PolicyModelConfig, RobotLabUsesIsaacSimJointOrderAndDefaultPose)
{
  // robot_lab was trained with FR, FL, RR, RL joint order (the legacy single-model
  // RL block set controller joints to the same order). Its hip default is 0.0.
  const auto config = PolicyModelConfig::load(
    (modelRoot() / "onnx" / "robot_lab").string(), kRobotJoints, kStandPos);
  const std::vector<std::string> expected_order = {
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
  };
  EXPECT_EQ(config.joint_order, expected_order);
  EXPECT_EQ(config.model_to_robot[0], 3);   // FR hip -> robot index 3
  EXPECT_EQ(config.robot_to_model[0], 3);   // FL hip <- model index 3
  EXPECT_EQ(config.model_to_robot[6], 9);   // RR hip -> robot index 9
  EXPECT_FLOAT_EQ(config.default_dof_pos[0], 0.0f);
  EXPECT_FLOAT_EQ(config.default_dof_pos[1], 0.8f);
  EXPECT_FLOAT_EQ(config.default_dof_pos[2], -1.5f);
  const auto default_robot = config.defaultPositionRobotOrder();
  EXPECT_FLOAT_EQ(default_robot[0], 0.0f);   // FL hip
  EXPECT_FLOAT_EQ(default_robot[3], 0.0f);   // FR hip
  const std::array<float, kPolicyJointCount> zero_actions{};
  EXPECT_EQ(config.targetPositionRobotOrder(zero_actions), default_robot);
  EXPECT_FLOAT_EQ(config.action_scale, 0.25f);
}

TEST(PolicyModelConfig, RejectsMissingBaseLinearVelocitySource)
{
  const std::string yaml =
    R"(model_name: "no_linvel.pt"
num_observations: 6
observations: [commands, lin_vel]
num_of_dofs: 12
clip_obs: 100.0
action_scale: 0.25
hip_scale_reduction: 1.0
lin_vel_scale: 2.0
ang_vel_scale: 0.25
dof_pos_scale: 1.0
dof_vel_scale: 0.05
rl_kp: [20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20]
rl_kd: [0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
)";
  const auto dir = makeTempModelDir("lin_vel", yaml);
  try
  {
    (void)PolicyModelConfig::load(dir.string(), kRobotJoints, kStandPos);
    FAIL() << "expected lin_vel observation to be rejected";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_NE(std::string(e.what()).find("lin_vel"), std::string::npos);
    EXPECT_NE(std::string(e.what()).find("linear velocity"), std::string::npos);
  }
  std::filesystem::remove_all(dir);
}

TEST(RLModelManager, EagerlyLoadsConfiguredSlotsAndBindsBySlot)
{
  const std::map<std::string, rl_quadruped_controller::PolicyModelSlot> slots = {
    {"rl", {"himloco", "", ""}},
    {"stand", {"robot_lab", "", ""}},
  };
  RLModelManager manager(modelRoot(), kRobotJoints, kStandPos, slots);
  EXPECT_EQ(manager.slots(), std::vector<std::string>({"rl", "stand"}));
  EXPECT_EQ(manager.loadedModels(), std::vector<std::string>({"himloco", "robot_lab"}));
  const auto rl = manager.modelForSlot("rl");
  ASSERT_TRUE(rl);
  EXPECT_EQ(rl->config.id, "himloco");
  EXPECT_EQ(rl->backend_name, "onnx");
  EXPECT_NE(rl->model_file.find("/onnx/himloco/"), std::string::npos);
  const auto stand = manager.modelForSlot("stand");
  ASSERT_TRUE(stand);
  EXPECT_EQ(stand->config.id, "robot_lab");
  EXPECT_EQ(stand->config.joint_order[0], "FR_hip_joint");
  EXPECT_THROW(manager.modelForSlot("down"), std::runtime_error);

  // Unknown folder fails at construction (eager load, no lazy failure later).
  const std::map<std::string, rl_quadruped_controller::PolicyModelSlot> bad = {
    {"rl", {"no_such_model", "", ""}},
  };
  EXPECT_THROW(RLModelManager(modelRoot(), kRobotJoints, kStandPos, bad), std::runtime_error);
  // Empty slot configuration is rejected.
  const std::map<std::string, rl_quadruped_controller::PolicyModelSlot> empty;
  EXPECT_THROW(RLModelManager(modelRoot(), kRobotJoints, kStandPos, empty), std::runtime_error);
}

TEST(RLModelManager, LoadsHimlocoWithEveryCompiledBackend)
{
  const auto backends = rl_inference::availableInferenceBackends();
  ASSERT_FALSE(backends.empty());
  std::map<std::string, rl_quadruped_controller::PolicyModelSlot> slots;
  for (std::size_t i = 0; i < backends.size(); ++i)
  {
    // Each slot selects a backend via robot_control.yaml's per-slot override.
    slots["slot" + std::to_string(i)] = {"himloco", backends[i], ""};
  }
  RLModelManager manager(modelRoot(), kRobotJoints, kStandPos, slots);
  EXPECT_EQ(manager.loadedModels(), std::vector<std::string>({"himloco"}));
  for (std::size_t i = 0; i < backends.size(); ++i)
  {
    const auto model = manager.modelForSlot("slot" + std::to_string(i));
    ASSERT_TRUE(model);
    EXPECT_EQ(model->backend_name, backends[i]);
    if (backends[i] == "torch")
    {
      EXPECT_NE(model->model_file.find("/pytorch/himloco/himloco.pt"), std::string::npos);
    }
    else if (backends[i] == "onnx")
    {
      EXPECT_NE(model->model_file.find("/onnx/himloco/himloco.onnx"), std::string::npos);
    }
    else if (backends[i] == "mnn")
    {
      EXPECT_NE(model->model_file.find("/mnn/himloco/himloco.mnn"), std::string::npos);
    }
  }
}

TEST(PolicyModelConfig, GetUpUsesTypeMajorTrainingOrderAndTermHistory)
{
  const auto config = PolicyModelConfig::load(
    (modelRoot() / "onnx" / "stand_up").string(), kRobotJoints, kStandPos);
  EXPECT_EQ(config.id, "stand_up");
  EXPECT_EQ(config.history_order, "term");
  EXPECT_EQ(config.historySteps(), 5u);
  EXPECT_EQ(config.modelInputSize(), 210u);
  EXPECT_EQ(config.observation_widths, std::vector<int>({3, 3, 12, 12, 12}));
  EXPECT_EQ(config.input_name, "observations");
  EXPECT_EQ(config.output_name, "actions");
  EXPECT_EQ(config.controller_joint_order, kRobotJoints);
  const std::vector<std::string> expected_order = {
    "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
    "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
    "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
  };
  EXPECT_EQ(config.joint_order, expected_order);
  EXPECT_EQ(config.model_to_robot[0], 0);   // FL hip
  EXPECT_EQ(config.model_to_robot[1], 3);   // FR hip
  EXPECT_EQ(config.model_to_robot[2], 6);   // RL hip
  EXPECT_EQ(config.model_to_robot[3], 9);   // RR hip
  EXPECT_EQ(config.model_to_robot[4], 1);   // FL thigh
  EXPECT_EQ(config.model_to_robot[8], 2);   // FL calf
  EXPECT_EQ(config.model_to_robot[11], 11); // RR calf
  EXPECT_NEAR(config.action_scale, 0.5, 1e-12);
  EXPECT_NEAR(config.action_ema_alpha, 0.6, 1e-12);
  EXPECT_NEAR(config.rl_kp[0], 25.0, 1e-12);
  EXPECT_NEAR(config.rl_kd[0], 0.5, 1e-12);
  EXPECT_TRUE(config.auto_stand_to_rl);
  EXPECT_NEAR(config.stand_complete_gravity_z, -0.90, 1e-12);
  EXPECT_NEAR(config.stand_complete_joint_error, 0.35, 1e-12);
  EXPECT_NEAR(config.stand_complete_hold_seconds, 0.30, 1e-12);

  const auto robot_default = config.defaultPositionRobotOrder();
  const std::vector<float> expected_robot_default = {
    0.1f, 0.8f, -1.5f, -0.1f, 0.8f, -1.5f,
    0.1f, 1.0f, -1.5f, -0.1f, 1.0f, -1.5f,
  };
  for (std::size_t r = 0; r < expected_robot_default.size(); ++r)
  {
    EXPECT_NEAR(robot_default[r], expected_robot_default[r], 1e-6f);
  }
}

}  // namespace
