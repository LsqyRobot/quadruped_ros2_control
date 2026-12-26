// Tests for the RL policy manifest / model manager / joint-order adapter.
#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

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
    (modelRoot() / "himloco").string(), kRobotJoints, kStandPos);
  EXPECT_EQ(config.id, "himloco");
  EXPECT_EQ(config.model_name, "himloco.pt");
  EXPECT_EQ(config.inference_backend, "torch");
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
  // robot_lab was trained with FR, FL, RR, RL joint order (the old gazebo.yaml
  // RL block set controller joints to the same order). Its hip default is 0.0.
  const auto config = PolicyModelConfig::load(
    (modelRoot() / "robot_lab").string(), kRobotJoints, kStandPos);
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

TEST(RLModelManager, LoadsCachesAndSwitchesModels)
{
  RLModelManager manager(modelRoot(), kRobotJoints, kStandPos);
  const auto available = manager.availableModels();
  EXPECT_NE(std::find(available.begin(), available.end(), "himloco"), available.end());
  EXPECT_NE(std::find(available.begin(), available.end(), "legged_gym"), available.end());
  EXPECT_NE(std::find(available.begin(), available.end(), "robot_lab"), available.end());
  EXPECT_TRUE(manager.loadedModels().empty());
  EXPECT_FALSE(manager.activeModel());

  manager.activateNow("himloco");
  std::string error;
  auto himloco = manager.activeModel();
  ASSERT_TRUE(himloco);
  EXPECT_EQ(manager.activeModelName(), "himloco");
  EXPECT_EQ(himloco->backend_name, "torch");
  EXPECT_NE(himloco->model_file.find("himloco.pt"), std::string::npos);
  EXPECT_EQ(manager.loadedModels(), std::vector<std::string>({"himloco"}));
  EXPECT_FALSE(manager.hasPending());

  manager.requestSwitch("robot_lab");
  EXPECT_TRUE(manager.hasPending());
  EXPECT_EQ(manager.pendingModelName(), "robot_lab");
  EXPECT_EQ(manager.activeModelName(), "himloco");  // not loaded/applied yet
  EXPECT_TRUE(manager.applyPending(&error));
  EXPECT_TRUE(error.empty());
  EXPECT_EQ(manager.activeModelName(), "robot_lab");
  EXPECT_FALSE(manager.hasPending());
  EXPECT_EQ(manager.loadedModels(), std::vector<std::string>({"himloco", "robot_lab"}));

  // Switching back to a cached model must not reload it.
  manager.requestSwitch("himloco");
  EXPECT_TRUE(manager.hasPending());
  EXPECT_TRUE(manager.applyPending(&error));
  EXPECT_EQ(manager.activeModelName(), "himloco");
  EXPECT_EQ(manager.activeModel().get(), himloco.get());

  // Requesting the active model is a no-op; unknown/corrupt requests are rejected.
  manager.requestSwitch("himloco");
  EXPECT_FALSE(manager.hasPending());
  EXPECT_THROW(manager.requestSwitch("does_not_exist"), std::runtime_error);
  EXPECT_FALSE(manager.hasPending());

  const auto preloaded = manager.preload("legged_gym");
  ASSERT_TRUE(preloaded);
  EXPECT_EQ(manager.activeModelName(), "himloco");
  EXPECT_EQ(manager.loadedModels(), std::vector<std::string>({"himloco", "legged_gym", "robot_lab"}));

  manager.requestSwitch("robot_lab");
  manager.cancelPending();
  EXPECT_FALSE(manager.hasPending());
  EXPECT_EQ(manager.activeModelName(), "himloco");
}

TEST(RLModelManager, AutoResolvesConvertedPolicyForOnnxBackend)
{
  bool has_onnx = false;
  for (const auto& name : rl_inference::availableInferenceBackends())
  {
    has_onnx = has_onnx || name == "onnx";
  }
  if (!has_onnx)
  {
    GTEST_SKIP() << "onnx backend not compiled in this build";
  }
  RLModelManager manager(modelRoot(), kRobotJoints, kStandPos, "onnx");
  const auto model = manager.preload("himloco");
  ASSERT_TRUE(model);
  EXPECT_EQ(model->backend_name, "onnx");
  EXPECT_NE(model->model_file.find("himloco.onnx"), std::string::npos);
  EXPECT_FALSE(manager.activeModel());
  manager.activateNow("himloco");
  EXPECT_EQ(manager.activeModelName(), "himloco");
}

}  // namespace
