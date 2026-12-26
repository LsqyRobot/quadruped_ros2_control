# RL Quadruped Controller

Unitree Go2 的 RL 控制器插件（`rl_quadruped_controller/LeggedGymController`），由
`controller_manager` 加载。当前版本（`v0.0.4`）重点是**多策略模型管理与联合顺序适配**：

- 所有策略模型（himloco / legged_gym / robot_lab / 未来的站立足、趴下策略等）放在
  `<go2_description>/config/<model_id>/`，每个目录一个 `config.yaml` 清单；
- `RLModelManager` 负责发现、加载、缓存和切换策略模型（available / loaded / pending / active）；
- `PolicyModelConfig` 解析清单，并把模型自己的 `joint_order` 同时用于观测编码与 action 解码，
  使不同训练工程的不同 action 索引顺序不再写死在控制器里；
- 通过 `/rl_quadruped_controller/model_request` 可在 RL 运行中热切换模型（推理边界生效）；
- **旧 Kalman Estimator / KDL robot model / LowPassFilter 已删除**（`Estimator.cpp`、
  `QuadrupedRobot.cpp`、`RobotLeg.cpp`、`LowPassFilter.cpp` 等）；后续站立/趴下也应由模型驱动，
  `CtrlComponent::model_manager_` 已作为各 FSM 状态可共享的 manager 入口。

> v0.0.3 的 500 Hz 本体观测队列、50 Hz sampler/inference、100 帧队列与 Torch/ONNX/MNN
> 后端抽象仍然保留；详见 [`docs/validation/v0.0.3`](../../docs/validation/v0.0.3/README.md)
> 与 [`libraries/rl_inference`](../../libraries/rl_inference/README.md)。

## 目录结构（头文件全部在 include/）

```text
include/rl_quadruped_controller/
  RlQuadrupedController.h                  # controller_manager plugin
  FSM/StateRL.h                            # RL 状态（消费 manager 的 active model）
  FSM/StateFixedStand.h                    # 既有 PD 站立（未来可替换为模型）
  control/CtrlComponent.h                  # node + shared model_manager
  model/PolicyModelConfig.h                # 模型清单解析 + joint order/action adapter
  model/RLModelManager.h                   # 模型发现/加载/缓存/切换
  observation/ObservationSource.h          # 观测源纯接口
  observation/ProprioceptiveObservation.h  # 本体观测（500 Hz 更新，100 帧队列）
  observation/ObservationQueue.h           # 泛型线程安全有界队列
  observation/ObservationHistory.h         # 后端无关历史（newest→oldest）
src/                                       # 仅 .cpp；src/ 不持有头文件
  RlQuadrupedController.cpp
  FSM/StateRL.cpp, FSM/StateFixedStand.cpp
  model/PolicyModelConfig.cpp, model/RLModelManager.cpp
  observation/ObservationHistory.cpp, observation/ProprioceptiveObservation.cpp
test/
  test_model_manager.cpp                   # manifest/joint-order/manager 切换 gtest
  test_observation_pipeline.cpp            # queue/history gtest
```

## 数据流

```text
controller_manager update @ 500 Hz
  -> StateRL::run() 捕获 ProprioceptiveFrame（IMU/关节/命令/上一动作，last_action 为模型 joint_order）
  -> ProprioceptiveObservation 有界队列（100 帧）
  -> 50 Hz sampler 线程 (locked latest)
  -> RLModelManager::activeModel() 取得当前 LoadedPolicyModel 快照
  -> PolicyModelConfig 将模型顺序的 dof/action 与机器人顺序互换
  -> 50 Hz inference 线程 (latest-wins)
  -> active_model->backend->infer({input_name: [1, num_observations * history_steps]})
  -> clip/hip-scale（模型顺序）-> action_scale + default_dof_pos -> 机器人顺序目标/kp/kd
  -> command_mutex_ 保护 shared CommandState -> controller 线程 setCommand()
```

- `last_action`、`actions` 观测、`rl_kp/rl_kd`、clip 动作、hip 索引、`default_dof_pos`、
  `torque_limits` 都按模型清单的 `joint_order` 解释；观测 `dof_pos`/`dof_vel` 也按
  `joint_order` 从机器人状态重排。`commands` 3 维与 `gravity_vec` 3 维不受 joint order 影响。
- 切换模型（`refreshActiveModel`）发生在 inference 边界：清理 observation/inference 队列、
  history、last_action，并从新模型的 `default_dof_pos`/`rl_kp/rl_kd` 重置命令；切换后的第一帧
  last_action 为 0，避免把旧模型动作喂给新模型。
- **不再支持 `lin_vel` 观测**：Estimator 移除后没有 base linear velocity 来源；
  `PolicyModelConfig::load` 会明确拒绝 `lin_vel`/`base_lin_vel`（当前三个模型的 config 都未使用）。
  Estimator 原有的 `safety()` 自动回 PASSIVE 路径也一并移除；目前 FSM 切换仅由
  `/control_input` 的 command 驱动。需要这些能力时，应由独立状态源/监控模块提供，而不是塞回
  FSM/Estimator。

## 模型清单 `config.yaml`

模型目录 `descriptions/unitree/go2_description/config/<model_id>/config.yaml`。与 v0.0.3 相比，
**新增/明确的字段**：

| 字段 | 必填 | 语义 |
|---|---|---|
| `model_name` | 是 | 默认策略文件名（如 `himloco.pt`）；ONNX/MNN 且 `inference_model` 为空时自动用同 stem 的 `.onnx`/`.mnn` |
| `inference_backend` | 否 | 该模型自己的后端（`torch`/`onnx`/`mnn`）；缺省用 controller 参数 |
| `inference_model` | 否 | 该模型自己的策略文件；缺省时用 controller 的 `inference_model`（若空则自动转换文件）；显式写 `""` 表示该模型自动选择 |
| `input_name` / `output_name` | 否 | 张量 IO 名；默认 `observations` / `actions` |
| `observations` | 是 | 观测段列表，支持 `commands`(3)、`ang_vel`(3)、`gravity_vec`(3)、`dof_pos`(12)、`dof_vel`(12)、`actions`(12) |
| `observations_history` | 否 | 历史帧 id（`0` 最新）；缺失/空=无历史。`[5..0]` 时输入宽 45×6=270 |
| `joint_order` | 否 | **模型自身 12 关节顺序**（action 输出、dof 观测、所有 per-joint 数组都用此顺序）；缺省 = controller `joints`（FL, FR, RL, RR） |
| `default_dof_pos` | 否 | 模型顺序的 12 个默认站姿；缺省用 controller `stand_pos` 按 `joint_order` 映射 |
| `rl_kp` / `rl_kd` | 是 | 12 个值，**模型顺序**；输出时映射到机器人顺序 |
| `clip_actions_lower/upper` | 否 | 12 个值，模型顺序 |
| `hip_scale_reduction_indices` | 否 | 模型顺序的 action 索引 |
| `action_scale` | 是 | 标量 |
| `clip_obs`、`lin_vel_scale`、`ang_vel_scale`、`dof_pos_scale`、`dof_vel_scale` | 是 | 观测缩放；`commands_scale` 保持 v0.0.2 语义 `[lin, lin, ang]` |
| `num_observations`、`num_of_dofs` | 是 | 前者须等于 `observations` 列表宽度×history 的逐帧宽度；后者必须 12 |
| `framework`、`decimation` | 否 | 元数据；`torque_limits` 可选解析/校验（12 值），当前控制器尚未消费 |

- `joint_order` 必须是 `robot_control.yaml` 中 `joints` 的一个排列。当前 himloco / legged_gym
  是 FL, FR, RL, RR；**robot_lab 是 FR, FL, RR, RL**（沿用旧 gazebo.yaml RL 的 joints 顺序，
  并补了 `default_dof_pos` hips=0.0）。若某个训练工程实际是别的顺序，直接改该模型的
  `joint_order` 以及对应的 per-joint 数组即可。一个 `joint_order` 同时描述 action 与 dof 观测顺序；
  如果将来某个工程连 action 顺序和 dof 观测顺序都不同，需要再拆成两个字段（当前未做）。
- 规则：**所有 per-joint 标量数组（clip、kp/kd、default pos、hip indices、torque limits）
  都按模型顺序书写**；`action_scale` 是标量；`joint_order` 之外不再有隐藏的 FL/FR/RL/RR 假设。

## `RLModelManager` API 与切换流程

头文件 `include/rl_quadruped_controller/model/RLModelManager.h`：

| 方法 | 说明 |
|---|---|
| `availableModels()` | 扫描 root 下含 `config.yaml` 的目录 |
| `activeModel()` / `activeModelName()` | 当前模型快照（`shared_ptr<const LoadedPolicyModel>`，跨线程安全） |
| `requestSwitch(id)` | 校验并登记 pending；不阻塞加载 |
| `pendingModelName()` / `hasPending()` | 待加载/待切换模型 |
| `applyPending(error)` | 在推理线程安全点加载（若未缓存）并激活；失败保留旧 active、清 pending、写入 error |
| `activateNow(id)` | 启动时立即加载并激活（controller `on_configure` 使用） |
| `preload(id)` | 只加载到缓存，不切换；以后切换即时生效 |
| `loadedModels()` / `cancelPending()` | 缓存列表 / 取消待切换 |

- Controller 在 `on_configure` 初始化 manager：`models_root = <robot_pkg share>/config`，
  以 `model_folder` 作为初始模型；manager 通过 `CtrlComponent::model_manager_` 共享给
  `StateRL`，未来模型驱动的站立足/趴下状态也可复用同一实例。
- 运行时切换：

  ```bash
  ros2 topic pub --once /rl_quadruped_controller/model_request \
    std_msgs/msg/String "{data: legged_gym}"
  ```

  - topic 默认名 `/rl_quadruped_controller/model_request`，可用 `model_request_topic` 覆盖。
  - pending 在 RL inference 线程的下一次安全点生效；未进入 RL 时请求会保留，进入 RL 时生效。
  - 已加载模型命中缓存（不重复 load）；旧模型仍被当前 inference 快照持有，安全释放。
  - 失败（未知模型、清单错误、文件/后端错误）只记录错误并保留旧 active；需要重新请求。
  - 注意：`preload` 是 C++ API，当前没有单独 ROS service；运行中请求只做 pending/switch。

## 运行参数（`robot_control.yaml`）

```yaml
rl_quadruped_controller:
  ros__parameters:
    update_rate: 500
    robot_pkg: "go2_description"
    model_folder: "himloco"                  # 初始模型
    model_request_topic: "/rl_quadruped_controller/model_request"
    observation_rate_hz: 500.0
    inference_rate_hz: 50.0
    observation_queue_size: 100
    inference_backend: "torch"               # 默认后端；模型 config 的 inference_backend 优先
    inference_model: ""                      # 缺省策略文件；模型 config 的 inference_model 优先；空=自动
```

旧的 `feet_names`、`base_name`、`foot_force_*` 已从 RL 参数块移除（Estimator 删除后无消费者）；
`stand_pos`/`down_pos`/`stand_kp`/`stand_kd` 仍是 FixedStand/FixedDown 旧 PD 状态与
`default_dof_pos` fallback 使用。`StateFixedStand`/`StateFixedDown` 仍是旧 PD 实现，
**尚未改成模型驱动**；后续可把新模型加入 model folder，用同一 manager 绑定到相应状态。

## 构建 / 运行 / 测试

```bash
source scripts/env.sh
bash scripts/build.sh
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
# 运行中切换（可选）：
ros2 topic pub --once /rl_quadruped_controller/model_request std_msgs/msg/String "{data: legged_gym}"

bash scripts/run_rl_pipeline_probe.sh
# 测试热切换 himloco -> legged_gym -> himloco：
bash scripts/run_rl_pipeline_probe.sh --switch-model legged_gym --switch-model himloco
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
bash scripts/run_tests.sh -m "not integration"   # 含 header/assets/static 契约
```

当前验证：Build 9 packages 成功；静态 17 passed；`test_model_manager` 6 cases
（含 reversed/rotated `joint_order` 映射、manager 切换、ONNX 自动转换）与 observation 5 cases、
`rl_inference` 19 cases 通过；RL probe 默认 Torch、ONNX、MNN 与 himloco→legged_gym→himloco
热切换均完成 500 Hz updates / ≈50 Hz inference。

未验收/限制：策略质量与长时稳定性未做完整验收；`lin_vel` 观测/Estimator safety 回退不再提供；
其它 model_folder 的 ONNX/MNN 转换与验证仍需单独做；模型驱动的站立足/趴下状态尚未实现。
