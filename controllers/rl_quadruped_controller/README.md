# RL Quadruped Controller

Unitree Go2 的 RL 控制器插件（`rl_quadruped_controller/LeggedGymController`），由
`controller_manager` 加载。当前 `v0.0.4` 重点是**按 FSM 槽位一次性加载多策略模型**：

- `robot_control.yaml` 的 `policy_models.<fsm_slot>` 声明每个 FSM 状态需要哪些策略
  （默认 `rl=himloco`、`stand=himloco`；`down` 未配置，仍走旧 PD）；
- Controller 初始化时**一次性加载所有配置的模型**（Torch/ONNX/MNN 都通过统一的
  `rl_inference::InferenceBackend` 纯虚接口），加载失败直接使 `on_configure` 报错；
- FSM 状态按槽位绑定自己的模型：`StateRL` 取 `rl` 槽；配置了 `stand`/`down` 槽后，
  `FixedStand`/`FixedDown` 由通用 `PolicyState` 驱动（未配置则保留旧 PD 实现）。
  **策略切换随 FSM 状态切换发生，不需要运行时 topic/pending 队列**；
- 模型清单的 `joint_order` 负责不同训练工程的 action/dof 观测索引顺序映射；
- **旧 Kalman Estimator / KDL robot model / LowPassFilter 已删除**；RL 不再加载 URDF/
  质量/惯量/运动学信息。

> v0.0.3 的 500 Hz 本体观测队列、50 Hz sampler/inference、100 帧队列与纯虚后端抽象保留；
> 详见 [`docs/validation/v0.0.3`](../../docs/validation/v0.0.3/README.md) 与
> [`libraries/rl_inference`](../../libraries/rl_inference/README.md)。

## 目录结构（头文件全部在 include/）

```text
include/rl_quadruped_controller/
  RlQuadrupedController.h                  # controller_manager plugin
  FSM/PolicyState.h                        # 通用模型驱动状态（观测/推理/动作映射）
  FSM/PolicyTransition.h                   # RL / STAND / DOWN 的 command -> FSM 映射
  FSM/StateRL.h                            # PolicyState 的 rl 槽薄包装
  FSM/StateFixedStand.h                    # 未配置 stand 槽时的旧 PD fallback
  control/CtrlComponent.h                  # node + shared model_manager
  model/PolicyModelConfig.h                # 模型清单解析 + joint order/action adapter
  model/RLModelManager.h                   # 启动时按 FSM 槽位 eager-load 的模型注册表
  observation/ObservationSource.h          # 观测源纯接口
  observation/ProprioceptiveObservation.h  # 本体观测（500 Hz 更新，100 帧队列）
  observation/ObservationQueue.h           # 泛型线程安全有界队列
  observation/ObservationHistory.h         # 后端无关历史（newest→oldest）
src/                                       # 仅 .cpp；src/ 不持有头文件
  RlQuadrupedController.cpp
  FSM/PolicyState.cpp, FSM/StateFixedStand.cpp
  model/PolicyModelConfig.cpp, model/RLModelManager.cpp
  observation/ObservationHistory.cpp, observation/ProprioceptiveObservation.cpp
test/
  test_model_manager.cpp                   # manifest/joint-order/eager-slot-manager gtest
  test_policy_state.cpp                    # command -> FSM transition mapping gtest
  test_observation_pipeline.cpp            # queue/history gtest
```

## 数据流

```text
controller on_configure: policy_models (YAML) -> RLModelManager 一次性加载全部槽位
controller on_activate:  StateRL -> modelForSlot("rl"); 若配置 stand/down 槽则对应 Fixed 状态用 PolicyState
controller_manager update @ 500 Hz
  -> PolicyState::run() 捕获 ProprioceptiveFrame（IMU/关节/命令/上一动作，last_action 为模型 joint_order）
  -> ProprioceptiveObservation 有界队列（100 帧）
  -> 50 Hz sampler 线程 (locked latest)
  -> active_model_->backend->infer({input_name: [1, num_observations * history_steps]})
  -> PolicyModelConfig 把模型顺序的 dof 观测与 action 与机器人顺序互换
  -> clip/hip-scale（模型顺序）-> action_scale + default_dof_pos -> 机器人顺序目标/kp/kd
  -> command_mutex_ 保护 shared CommandState -> controller 线程 setCommand()
```

- FSM 状态切换 = 策略切换：`StateRL` 构造时固定绑定 `rl` 槽；若配置了 `stand`/`down` 槽，
  `FixedStand`/`FixedDown` 构造为 `PolicyState` 并绑定对应槽（否则用旧 PD `StateFixedStand`/
  `StateFixedDown`）。没有运行时模型切换 topic、pending 队列或热加载路径。
- `last_action`、`actions` 观测、`rl_kp/rl_kd`、clip 动作、hip 索引、`default_dof_pos`、
  `torque_limits` 都按模型清单的 `joint_order` 解释；观测 `dof_pos`/`dof_vel` 也按
  `joint_order` 从机器人状态重排。`commands` 3 维与 `gravity_vec` 3 维不受 joint order 影响。
- **不再支持 `lin_vel` 观测**：Estimator 移除后没有 base linear velocity 来源；
  `PolicyModelConfig::load` 会明确拒绝 `lin_vel`/`base_lin_vel`（当前三个模型 config 均不需要）。
  Estimator 原有的 `safety()` 自动回 PASSIVE 路径也一并移除；目前 FSM 切换仅由
  `/control_input` 的 command 驱动。需要时由独立状态源/监控模块提供，不塞回 FSM/Estimator。

## 策略资产布局（启动方式不变）

所有训练结果和参数都放在**对应机器人描述包**里，启动命令不随策略数量变化：

```text
descriptions/unitree/<robot>_description/
  config/
    robot_control.yaml          # 该机器人的 controller 参数；声明 policy_models.<slot>
    <model_folder>/             # 训练结果：可多个，每个一个目录
      config.yaml
      <weights>.pt / .onnx / .mnn
```

- 启动：仍是 `ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=<robot>_description`
  （或对应描述包的薄包装），不需要为每个策略/技能新增 launch 参数。
- 加一个训练结果：在 `<pkg_description>/config/<model_folder>/` 放模型和 `config.yaml`，
  然后在该包的 `robot_control.yaml` 里加 `policy_models.<slot>.folder: "<model_folder>"`
  （可选 per-slot backend/model override）。`RLModelManager` 以 `<robot_pkg>/config` 为
  root，启动时 eager-load 所有配置槽位。
- `policy_models.<slot>.*` **不再硬编码** `rl`/`stand`/`down`：`on_init` 从节点的参数
  overrides 动态发现所有 `policy_models.<slot>.*` 键并逐个声明/加载（`rl`/`stand`/`down`
  仍作为兼容默认值）。因此新增任意槽位无需改 controller 代码或启动方式。
- 当前 FSM 实际绑定的槽位仍是 `rl`（StateRL）、`stand`（模型驱动 FixedStand）和 `down`（可选
  FixedDown）；额外槽位会被加载并出现在 `configured slots`，但需要后续增加对应 FSM 状态/
  指令映射才会执行（多技能 FSM 属于后续待办）。

## 模型清单 `config.yaml`

模型目录 `descriptions/unitree/go2_description/config/<model_id>/config.yaml`。字段：

| 字段 | 必填 | 语义 |
|---|---|---|
| `model_name` | 是 | 默认策略文件名（如 `himloco.pt`）；ONNX/MNN 且 `inference_model` 为空时自动用同 stem 的 `.onnx`/`.mnn` |
| `inference_backend` | 否 | 该模型自己的后端（`torch`/`onnx`/`mnn`）；缺省用 slot/global 默认 |
| `inference_model` | 否 | 该模型自己的策略文件；缺省用 slot/global 覆盖/自动转换文件 |
| `input_name` / `output_name` | 否 | 张量 IO 名；默认 `observations` / `actions` |
| `observations` | 是 | 观测段列表，支持 `commands`(3)、`ang_vel`(3)、`gravity_vec`(3)、`dof_pos`(12)、`dof_vel`(12)、`actions`(12) |
| `observations_history` | 否 | 历史帧 id（`0` 最新）；缺失/空=无历史。`[5..0]` 时输入宽 45×6=270 |
| `joint_order` | 否 | **模型自身 12 关节顺序**；缺省 = controller `joints`（FL, FR, RL, RR） |
| `default_dof_pos` | 否 | 模型顺序的 12 个默认站姿；缺省用 controller `stand_pos` 按 `joint_order` 映射 |
| `rl_kp` / `rl_kd` | 是 | 12 个值，**模型顺序** |
| `clip_actions_lower/upper` | 否 | 12 个值，模型顺序 |
| `hip_scale_reduction_indices` | 否 | 模型顺序的 action 索引 |
| `action_scale` | 是 | 标量 |
| `clip_obs`、`lin_vel_scale`、`ang_vel_scale`、`dof_pos_scale`、`dof_vel_scale` | 是 | 观测缩放；`commands_scale` 保持 v0.0.2 语义 `[lin, lin, ang]` |
| `num_observations`、`num_of_dofs` | 是 | 前者须等于 `observations` 列表逐帧宽度；后者必须 12 |
| `framework`、`decimation` | 否 | 元数据；`torque_limits` 可选解析/校验（12 值），当前尚未消费 |

- 所有 per-joint 数组（clip、kp/kd、default pos、hip indices 等）**按 `joint_order` 模型顺序**书写；
  `StateRL` 用 `model_to_robot`/`robot_to_model` 做观测/动作映射。
- 当前 himloco / legged_gym 的 `joint_order` 为 FL, FR, RL, RR；**robot_lab 为 FR, FL, RR, RL**
  （旧 gazebo.yaml 的 RL joints 顺序），并补 `default_dof_pos` hips=0.0。
- 一个 `joint_order` 同时描述 action 与 dof 观测顺序；若某个工程二者顺序不同，需要后续拆字段。

## `robot_control.yaml`: FSM 槽位与一次性加载

```yaml
rl_quadruped_controller:
  ros__parameters:
    robot_pkg: "go2_description"
    # 启动时一次性加载全部槽位；键=FSM 槽名，folder=<robot_pkg>/config/<folder>
    policy_models:
      rl:
        folder: "himloco"
        # 可选 per-slot 覆盖（优先于模型 config.yaml）：
        # inference_backend: "onnx"     # torch | onnx | mnn
        # inference_model: "himloco.onnx"
      # 默认 stand 也用 himloco（直接调用现有策略，无专属 stand_up 模型）：
      # 能快速站立/进入 RL，但不是慢速受控起立，也不能从倾倒状态翻身站起。
      stand:
        folder: "himloco"
      # down 未配置：暂无趴下策略，FixedDown 保留旧 PD；如提供模型可加：
      # down:
      #   folder: "down_policy"
    update_rate: 500
    observation_rate_hz: 500.0
    inference_rate_hz: 50.0
    observation_queue_size: 100
    inference_backend: "onnx"    # 没有 per-slot/模型覆盖时的默认后端（v0.0.5 起）
    inference_model: ""          # 没有 per-slot/模型覆盖时的默认文件；空=自动
```

- **初始化**：`RlQuadrupedController::on_init` 动态发现并读取所有
  `policy_models.<slot>.{folder,inference_backend,inference_model}`；`on_configure` 构造
  `RLModelManager`，**一次性加载所有槽位**；任一模型失败则 `on_configure` 返回 ERROR。
  **默认 backend 是 `onnx`**，选 `onnx`/`mnn` 时默认加载同 stem 的 `.onnx`/`.mnn`。
- **切换 / 模型驱动的 FixedStand、FixedDown（第一版）**：由 FSM 状态自己绑定槽位实现。
  `StateRL` 绑定 `rl` 槽；若 `policy_models.stand` 存在，`FixedStand` 状态构造为
  `PolicyState(FIXEDSTAND, slot="stand", PolicyTransition::STAND)`；若 `policy_models.down`
  存在，`FixedDown` 构造为 `PolicyState(FIXEDDOWN, slot="down", PolicyTransition::DOWN)`；
  否则回退旧 PD `StateFixedStand`/`StateFixedDown`。配置后切换模型即切换 FSM 状态，
  状态进入/退出会启动/停止该状态自己的 50 Hz 推理线程并清空 history/队列。
  - 默认配置已启用 `stand=himloco`：FixedStand 状态是模型驱动的 PolicyState，直接调用
    现有 locomotion 策略；`down` 未配置，FixedDown 仍是旧 PD。使用 himloco 站立意味着
    **快速、非慢速受控起立**，且没有从倾倒/翻倒状态恢复的能力（训练域之外）；不是专属
    stand_up 策略，未做慢速/稳定姿态验收。
  - 模型状态沿用旧 PD 状态的 dwell 语义：进入 `STAND`/`DOWN` 后约 **1.8 s** 内不接受模式切换
    （防止 down 后立刻被同一按键切回），之后按 command 映射：
    - `STAND`: 1→PASSIVE，2→FIXEDDOWN，3→RL，默认 FIXEDSTAND；
    - `DOWN`: 1→PASSIVE，2→FIXEDSTAND，默认 FIXEDDOWN（进入时清 command=0，与旧 FixedDown 一致）；
    - `RL`: 1→PASSIVE，2→FIXEDDOWN，默认 RL。
  - 这些状态共用同一套 500 Hz 观测/50 Hz 推理与 `joint_order` 适配。默认 `rl` 与 `stand`
    都用 himloco（两个槽各自加载一份 backend）；`down` 未配置，仍走 PD fallback。
  - **第一版边界**：仓库没有专属 stand/down 训练策略。默认 stand 直接复用 himloco，只验证
    FSM/加载/推理链路，**不做慢速受控起立、稳定站位或翻倒恢复的验收**；如需如此应另训
    stand_up/recovery 策略。`down` 仍需专门模型，当前保持旧 PD。
- 旧配置兼容：若没有 `policy_models.rl.folder` 而存在旧 `model_folder`，controller 会把它当作
  `rl` 槽并打 warning（gazebo.yaml 等旧文件适用）。新配置请用 `policy_models`。
- 没有运行时模型切换 topic / pending / preload 接口；所有需要的模型在启动时已加载到内存。
- **默认 ONNX**：v0.0.5 起 `inference_backend: "onnx"` 为默认值（`robot_control.yaml` 与
  `RlQuadrupedController`/`PolicyModelConfig`/`RLModelManager` 的代码默认值均为 `onnx`）。
  `himloco`/`legged_gym`/`robot_lab` 的当前 `.pt` 都已转换为同目录 `.onnx`（opset 17，
  `observations` → `actions`），初始化时 eager-load；Torch vs ONNX 同 seed 最大绝对误差：
  himloco 1.3e-6、legged_gym 2.4e-6、robot_lab 7.6e-6。`himloco.mnn` 仍保留，可按需
  per-slot 覆盖为 `torch`/`mnn`。
- 转换命令（isaaclab 环境）：
  ```bash
  python3 scripts/tools/convert_rl_policy.py \
    --input descriptions/unitree/go2_description/config/legged_gym/policy.pt \
    --onnx  descriptions/unitree/go2_description/config/legged_gym/policy.onnx \
    --obs-dim 45
  # robot_lab 同理；himloco 的 obs-dim 为 270（history 6 × 45）
  ```

## `RLModelManager` API

头文件 `include/rl_quadruped_controller/model/RLModelManager.h`：

| 成员 | 说明 |
|---|---|
| `RLModelManager(root, joints, fallback_pos, slots, defaults...)` | 构造时 **eager load 全部 `slots`**；失败抛出带 slot/folder 的错误 |
| `availableModels()` | 扫描 root 下含 `config.yaml` 的模型目录 |
| `slots()` | 已配置的 FSM 槽名（如 `["rl"]`） |
| `loadedModels()` | 已加载的唯一模型 folder（启动后全部驻留） |
| `hasSlot(slot)` | 是否配置/加载了某个 FSM 槽（controller 据此决定模型驱动或 PD fallback） |
| `modelForSlot(slot)` | 返回该 FSM 槽的 `shared_ptr<const LoadedPolicyModel>`；未知槽抛错 |

- 每个槽位持有自己的 `LoadedPolicyModel`（含独立 `InferenceBackend`），所以不同槽可同时用
  不同模型/后端；共享的 `RLModelManager` 放在 `CtrlComponent` 中，未来各 FSM 状态取自己的槽。
- 模型只加载一次；没有 unload/重载 API。`policy_models` 里未列出的模型不会加载。
- 每个槽位加载时 backend 优先级：`policy_models.<slot>.inference_backend` >
  模型 `config.yaml` 的 `inference_backend` > controller 全局 `inference_backend`；文件同理。

## 构建 / 运行 / 测试

```bash
source scripts/env.sh
bash scripts/build.sh
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false

bash scripts/run_rl_pipeline_probe.sh
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
bash scripts/run_tests.sh -m "not integration"   # 含 header/assets/static 契约
```

当前验证：Build 9 packages 成功（无 warning）；静态 17 passed；`test_model_manager` 6 cases
（manifest/旋转 joint_order/robot_lab 顺序/eager 槽位/全部已编译 backend，默认 ONNX）、
`test_policy_state` 3 cases（command→FSM 映射）、observation 5 cases、`rl_inference` 19 cases；
RL probe 默认 **ONNX** `rl=himloco, stand=himloco` 全流程通过（`.onnx` 加载，backend=onnx；
FixedStand 模型驱动、down 为 PD；500 Hz updates / ≈50 Hz inference / 300 次推理）；
三个模型 ONNX 数值等价已核对；完整 pytest 29 passed（guide 回归）。

未验收/限制：默认 stand 用的是 himloco（不是专属 stand_up），**快、非慢速受控，不能从倾倒
状态翻身站起**；`down` 仍为旧 PD，没有训练好的趴下策略；策略质量与长时稳定性未做完整验收；
`lin_vel` 观测/Estimator safety 回退不提供；`joint_order` 同时覆盖 action 与 dof 观测；
无运行时 unload/reload；`legged_gym`/`robot_lab` 仅转换为 ONNX（无 MNN）；其它 model_folder
转换未验证。
