# RL Quadruped Controller

Unitree Go2 的 RL 控制器插件（`rl_quadruped_controller/LeggedGymController`），由
`controller_manager` 加载。**当前设计：3 状态 FSM（`PASSIVE / FIXEDDOWN / RL`，无
`FIXEDSTAND`）+ `RL` 内部 `stand_up → locomotion` 两个 phase + StandUp Action。**

- `robot_control.yaml` 的 `policy_models.<slot>` 声明策略：
  `rl=walk_natural`（**主运动模型**，v0.0.8 接入、当前权重 v13（2026-12-29 整体替换）；之后可换 folder，
  FSM 不变）、`stand=stand_up`（模型站立 getup，仅用于 RL 的 `stand_up` phase）、`down` 未配置
  （FIXEDDOWN 用 PD 轨迹）。
- Controller 初始化时一次性加载所有配置的模型（Torch/ONNX/MNN 都通过统一的
  `rl_inference::InferenceBackend` 纯虚接口），加载失败直接使 `on_configure` 报错；
  **策略切换在初始化后不重载**。
- **模型站立通过 ROS2 Action 调用**：`/rl_quadruped_controller/stand_up`
  （`control_input_msgs/action/StandUp`）。`StateRL` 在 `stand_up` phase 跑 `stand` 槽，
  达到稳定门限后自动在 state 内切到 `locomotion` phase 跑 `rl` 槽（当前 walk_natural）；
  没有 `FIXEDSTAND` 状态、没有 `StateFixedStand` 文件。
- 摔倒恢复：`RL locomotion` 检测到摔倒 → `PASSIVE` 阻尼 → `RL stand_up` → 自动
  `RL locomotion`；command 1/2 仍可手动覆盖。
- 模型清单的 `joint_order` 负责不同训练工程的 action/dof 观测索引顺序映射；
- **RL 不加载 URDF/质量/惯量/运动学信息**；无 Kalman Estimator / KDL robot model /
  LowPassFilter。

> **状态机、完整 command 表、StandUp Action 路径、精确门限与 Excalidraw 流程图**：
> [`docs/state_machine/README.md`](../../docs/state_machine/README.md)。
> 本文下面只保留实现与运行细节；两边如有冲突，以代码 + 该状态机文档为准并同步修正。
>
> 500 Hz 本体观测队列、50 Hz controller-time 采样 + inference worker、100 帧队列与纯虚后端抽象见
> [`libraries/rl_inference`](../../libraries/rl_inference/README.md)。

## 目录结构（头文件全部在 include/）

```text
include/rl_quadruped_controller/
  RlQuadrupedController.h                  # controller_manager plugin + StandUp action server + fall recovery
  FSM/PolicyState.h                        # 策略 runner（观测/推理/动作映射）；stand_up gate
  FSM/PolicyTransition.h                   # RL/DOWN 的 command 映射；STAND_UP 仅内部 phase
  FSM/StateRL.h                            # 复合 RL 状态：stand_up -> locomotion 两个 phase
  control/CtrlComponent.h                  # node + shared model_manager
  model/PolicyModelConfig.h                # 模型清单解析 + joint order/action adapter
  model/RLModelManager.h                   # 启动时按 slot eager-load 的模型注册表
  observation/ObservationSource.h          # 观测源纯接口
  observation/ProprioceptiveObservation.h  # 本体观测（500 Hz 更新，100 帧队列）
  observation/ObservationQueue.h           # 泛型线程安全有界队列
  observation/ObservationHistory.h         # 后端无关历史（newest→oldest）
src/                                       # 仅 .cpp；src/ 不持有头文件
  RlQuadrupedController.cpp
  FSM/PolicyState.cpp, FSM/StateRL.cpp
  model/PolicyModelConfig.cpp, model/RLModelManager.cpp
  observation/ObservationHistory.cpp, observation/ProprioceptiveObservation.cpp
test/
  test_model_manager.cpp                   # manifest/joint-order/eager-slot-manager gtest
  test_policy_state.cpp                    # command -> FSM mapping；无 FIXEDSTAND target gtest
  test_observation_pipeline.cpp            # queue/history gtest
```

## 数据流

```text
controller on_configure: policy_models (YAML) -> RLModelManager 一次性加载全部槽位
controller on_activate:  StateRL -> modelForSlot("rl"); 若配置 stand/down 槽则对应 Fixed 状态用 PolicyState
controller_manager update @ 500 Hz（MuJoCo 墙钟 / Webots sim time，由 use_sim_time 决定）
  -> PolicyState::run(time, period) 捕获 ProprioceptiveFrame（IMU/关节/命令/上一动作，last_action 为模型 joint_order）
  -> ProprioceptiveObservation 有界队列（100 帧）
  -> 50 Hz 采样：controller 时间戳到点（500 Hz tick；sim/wall），lock latest
  -> inference worker 线程（事件驱动，不 sleep 墙钟）
  -> active_model_->backend->infer({input_name: [1, num_observations * history_steps]})
  -> PolicyModelConfig 把模型顺序的 dof 观测与 action 与机器人顺序互换
  -> clip/hip-scale（模型顺序）-> action_scale + default_dof_pos -> 机器人顺序目标/kp/kd
  -> command_mutex_ 保护 shared CommandState -> controller 线程 setCommand()
```

- **时间源（v0.0.10）**：50 Hz 采样/统计与 `stand_up` 门限的计时使用 controller update 传入的
  `rclcpp::Time`（不是墙钟 `steady_clock`）；`PolicyState` 不再有 sampler 线程，只有
  inference worker。`RlQuadrupedController` 的 StandUp feedback 间隔/`elapsed_sec` 也用 `time`。
  FIXEDDOWN dwell、stand gate 的持续时间和 fall recovery 原本按 500 Hz tick 计数，因此随
  controller 时间（Webots 默认仿真时间）一起缩放。`use_sim_time` 由 launch 设置：MuJoCo 默认
  `false`（墙钟），Webots 默认 `true`（`Ros2Supervisor` 发 `/clock`）；PS5 node 的 UDP 超时、
  smoke/probe 的等待窗口仍墙钟。详见 [docs/webots.md](../../docs/webots.md) 与 [AGENTS.md](../../AGENTS.md)。
- 策略绑定：`StateRL` 内部 `stand_up` 绑定 `stand` 槽、`locomotion` 绑定 `rl` 槽；`FIXEDDOWN`
  默认用 `StateFixedDown` PD 轨迹（若配置 `down` 槽则用 `PolicyState(DOWN)`）。没有运行时模型
  切换 topic、pending 队列或热加载路径。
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
    robot_control.yaml              # controller 参数；选择 inference type + policy slots
    onnx/<model_folder>/            # inference type = onnx（默认）
      config.yaml
      <weights>.onnx
    pytorch/<model_folder>/         # inference type = pytorch（backend 名为 torch）
      config.yaml
      <weights>.pt
    mnn/<model_folder>/             # inference type = mnn
      config.yaml
      <weights>.mnn
```

- 启动：仍是 `ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=<robot>_description`
  （或对应描述包的薄包装），不需要为每个策略/技能新增 launch 参数。
- **推理类型在配置文件里选择，仅初始化时生效**：`robot_control.yaml` 的全局
  `inference_backend: "onnx"`（默认），或某个槽的
  `policy_models.<slot>.inference_backend: "onnx" | "pytorch" | "torch" | "mnn"`。
  `pytorch` 目录对应 backend 名 `torch`（`torch` 是 `pytorch` 的别名）。manager 在启动时
  解析 `<robot_pkg>/config/<type>/<folder>`，加载该目录里的 `config.yaml` 和权重文件；
  运行期间不提供类型/模型切换或重载，改完配置需要重新启动/重配置 controller。
  （兼容扁平布局：`config/<folder>/` 仍可作为 fallback。）
- 加一个训练结果：按需要把模型和 `config.yaml` 放到 `config/onnx/<model_folder>/`（默认类型；
  若要支持其它类型也放 `config/pytorch/<model_folder>/` / `config/mnn/<model_folder>/`），
  然后在该包的 `robot_control.yaml` 里加 `policy_models.<slot>.folder: "<model_folder>"`。
  同一个 folder 名在三个类型目录下可分别放不同格式权重；实际加载哪一个由
  `inference_backend` 在初始化时决定。`RLModelManager` 以 `<robot_pkg>/config` 为 root，
  启动时 eager-load 所有配置槽位。
- `policy_models.<slot>.*` **不再硬编码** `rl`/`stand`/`down`：`on_init` 从节点的参数
  overrides 动态发现所有 `policy_models.<slot>.*` 键并逐个声明/加载（`rl`/`stand`/`down`
  仍作为兼容默认值）。因此新增任意槽位无需改 controller 代码或启动方式。
- 当前 FSM 实际绑定的槽位仍是 `rl`（StateRL）、`stand`（模型驱动 FixedStand）和 `down`（可选
  FixedDown）；额外槽位会被加载并出现在 `configured slots`，但需要后续增加对应 FSM 状态/
  指令映射才会执行（多技能 FSM 属于后续待办）。

## 模型清单 `config.yaml`

模型目录 `descriptions/unitree/go2_description/config/<backend>/<model_id>/config.yaml`
（`backend` = `onnx`/`pytorch`/`mnn`）。字段：

| 字段 | 必填 | 语义 |
|---|---|---|
| `model_name` | 是 | 默认策略文件名（如 `walk_natural.pt`）；ONNX/MNN 且 `inference_model` 为空时自动用同 stem 的 `.onnx`/`.mnn` |
| `inference_backend` | 否 | 可选 manifest 覆盖（`torch`/`onnx`/`mnn`）；一般由 robot_control 的 slot/global 决定；优先顺序 slot > manifest > global |
| `inference_model` | 否 | 该模型自己的策略文件；缺省用 slot/global 覆盖/自动转换文件 |
| `input_name` / `output_name` | 否 | 张量 IO 名；默认 `observations` / `actions` |
| `observations` | 是 | 观测段列表，支持 `commands`(3)、`ang_vel`(3)、`gravity_vec`(3)、`dof_pos`(N)、`dof_vel`(N)、`actions`(N)；N=配置的关节数（Go2=12） |
| `observations_history` | 否 | 历史帧 id（`0` 最新）；缺失/空=无历史。`[5..0]` 时输入宽 45×6=270 |
| `joint_order` | 否 | **模型自身 N 关节顺序**（N=配置的关节数；Go2=12）；缺省 = controller `joints`（FL, FR, RL, RR） |
| `default_dof_pos` | 否 | 模型顺序的 N 个默认站姿；缺省用 controller `stand_pos` 按 `joint_order` 映射 |
| `rl_kp` / `rl_kd` | 是 | N 个值，**模型顺序** |
| `clip_actions_lower/upper` | 否 | N 个值，模型顺序 |
| `hip_scale_reduction_indices` | 否 | 模型顺序的 action 索引 |
| `action_scale` | 是 | 标量 |
| `action_ema_alpha` | 否 | 动作目标一阶 EMA α∈(0,1]，缺省 1（关闭）；进入 state 时从当前关节位置初始化；getup 0.6 |
| `history_order` | 否 | 缺省 `time`（整帧历史，legacy himloco）；`term` = IsaacLab `history_order=term`（每 term 历史连续；walk_natural 与 getup 都用 `term`） |
| `controller_joint_order` | 否 | 控制器默认关节顺序（当前 Go2: FL, FR, RL, RR 按腿）；缺省=robot_control `joints`，校验为关节名的排列 |
| `auto_stand_to_rl` / `stand_complete_*` | 否 | STAND→RL 自动交接（getup 用）：gravity z 阈值、默认姿态平均误差阈值、持续时间；缺省关闭 |
| `clip_obs`、`lin_vel_scale`、`ang_vel_scale`、`dof_pos_scale`、`dof_vel_scale` | 是 | 观测缩放；`commands_scale` 语义 `[lin, lin, ang]` |
| `num_observations`、`num_of_dofs` | 是 | 前者须等于 `observations` 列表逐帧宽度；后者必须等于 controller `joints` 的数量 N（Go2=12） |
| `framework`、`decimation` | 否 | 元数据；`torque_limits` 可选解析/校验（N 值），当前尚未消费 |

- 所有 per-joint 数组（clip、kp/kd、default pos、hip indices 等）**按 `joint_order` 模型顺序**书写；
  `StateRL` 用 `model_to_robot`/`robot_to_model` 做观测/动作映射。
- 当前 **walk_natural / himloco / legged_gym** 的 `joint_order` 为 per-leg FL, FR, RL, RR；
  **robot_lab 为 FR, FL, RR, RL**，并补 `default_dof_pos` hips=0.0；**`stand_up` 是
  joint-type-major（hips×4 → thighs×4 → calves×4）**。`walk_natural` 是 Newton 默认顺序（per-leg），
  不要照抄 `stand_up` 的 type-major；详见 walk_natural 的 README 与训练日志
  `Resolved joint names ... JointPositionAction`。
- 一个 `joint_order` 同时描述 action 与 dof 观测顺序；若某个工程二者顺序不同，需要后续拆字段。

### 关节数（v0.0.7 起由初始化配置决定，不再写死 12）

- **单一来源**：controller 初始化参数 `joints`（`robot_control.yaml`）；`N = joints.size()`。
  `PolicyModelConfig::load` 校验 manifest 的 `num_of_dofs == N`，并校验
  `joint_order` / `controller_joint_order` / `rl_kp` / `rl_kd` / `default_dof_pos` /
  `clip_actions_*` / `torque_limits` 的长度均为 N。`stand_pos`（manifest 缺省姿态回退）
  可省略；若提供则必须 N 个（`down_pos` 在 legacy FIXEDDOWN 路径需要 N 个）。
- 观测帧、`CommandState`、`last_action`、EMA、动作张量检查、共享 FSM 的
  `StateFixedDown` / `BaseFixedStand` 都按 N 动态分配；没有 `kPolicyJointCount` /
  `kProprioceptiveJointCount`。硬编码仅剩 3 维 command / 3 维角速度 / 4 元数等物理语义。
- 4-DOF Go2 之外的 manifest 单测：`test_model_manager` 的
  `SupportsConfiguredJointCountOtherThanTwelve` 验证 N=4 的观测宽度、joint 顺序映射和
  action/default/kp/kd；`num_of_dofs=12` 的 manifest 在 4 关节 controller 上被拒绝。
- **注意**：动态 DOF 只解决维度和顺序；轮足/人形/手指还需要相应的 action/observation 语义
  （如轮速、力矩、触觉等）与硬件插件；见 [todo.md](../../todo.md) §4/§5。

## `robot_control.yaml`: FSM 槽位与一次性加载

```yaml
rl_quadruped_controller:
  ros__parameters:
    robot_pkg: "go2_description"
    # 启动时一次性加载全部槽位；folder=<robot_pkg>/config/<inference_type>/<folder>
    policy_models:
      rl:
        folder: "walk_natural"
        # 可选 per-slot 覆盖（优先于模型 config.yaml / 全局默认）：
        # inference_backend: "pytorch"  # onnx | pytorch(torch) | mnn；仅初始化时生效
        # inference_model: "walk_natural.onnx"
      # 翻身站立：训练好的 IsaacLab Go2-GetUp-Mixed 策略 (go2_getup_final.pt)
      stand:
        folder: "stand_up"
        # config.yaml: 42×5 term-major 历史、按关节类型分组的 joint_order、
        # action_scale=0.5 / EMA α=0.6、auto_stand_to_rl=true...
      # down 未配置：暂无趴下策略，FIXEDDOWN 用 PD 轨迹；如提供模型可加：
      # down:
      #   folder: "down_policy"
    update_rate: 500
    observation_rate_hz: 500.0
    inference_rate_hz: 50.0
    observation_queue_size: 100
    # RL 摔倒恢复：RL locomotion -> PASSIVE 阻尼 -> RL stand_up -> RL locomotion
    fall_recovery:
      enabled: true
      gravity_z_threshold: -0.5   # projected gravity z > 此值视为倒（直立=-1）
      hold_seconds: 0.4
      damping_seconds: 0.6
    inference_backend: "onnx"    # 全局推理类型（默认 onnx）；仅初始化时生效
    inference_model: ""          # 没有 per-slot/模型覆盖时的默认文件；空=自动
```

- **初始化**：`RlQuadrupedController::on_init` 动态发现并读取所有
  `policy_models.<slot>.{folder,inference_backend,inference_model}`；`on_configure` 构造
  `RLModelManager`，按初始化时选定的推理类型解析 `config/<type>/<folder>/`，
  **一次性加载所有槽位**；任一模型失败则 `on_configure` 返回 ERROR。**默认类型是 `onnx`**；
  选 `onnx`/`mnn` 时默认加载同 stem 的 `.onnx`/`.mnn`，选 `pytorch`/`torch` 时加载 `.pt`。
  backend/type 只在初始化和启动时读取一次，没有运行时切换。
- **FSM：3 状态 + RL 内部 phase**：
  - FSM 状态只有 `PASSIVE` / `FIXEDDOWN` / `RL`。RL 包没有 `StateFixedStand.{h,cpp}`，
    没有 `PolicyTransition::STAND` 与 command 3→RL 路径；`FSMStateName::FIXEDSTAND`
    只属于独立 guide 控制器。**RL controller 不构造、不返回、不发布 `fixed stand`。**
  - `PolicyTransition`：`RL` → 1→PASSIVE、2→FIXEDDOWN、默认 RL；`DOWN` → 1→PASSIVE、
    默认 FIXEDDOWN；`STAND_UP` 是内部 phase（`policyCommandTarget(STAND_UP, …)` 只返回 RL，
    不会被 FSM 使用）。
  - **`StateRL` 是复合状态**：内部 `stand_up` phase（`stand` 槽，stand_up ONNX）→ 稳定后
    自动切 `locomotion` phase（`rl` 槽 = 主运动模型，当前 walk_natural）。`fsm_state` 始终是 `rl`；
    `/rl_quadruped_controller/rl_phase` 发布 `stand_up` / `locomotion`（非 RL 为空）。
    `stand_up` 与 `locomotion` 各有一个 `PolicyState` runner（各自 500 Hz 观测 / 50 Hz
    controller-time 采样 / inference worker / 100 帧队列）；切换 phase 时不发生 FSM 转移，进入 stand_up 时清 command 与
    整条 twist（vx/vy/vz/roll/pitch/rz），locomotion 以零速度起步。
  - `FIXEDDOWN`：默认 PD 轨迹（无 `down` 槽；tanh 1.2 s 插值 → `down_pos`，1.8 s dwell 后才
    接受切换）。dwell 后只有 `command 1 → PASSIVE`，`0/2/3` 保持 FIXEDDOWN（command 2 不再
    去站立）；进入时清 command=0。若配置 `down` 槽，走 `PolicyState(DOWN)`，command 映射相同。
  - `PASSIVE`：kp=0 / kd=1 阻尼；进入清 command=0；只有 `command 2 → FIXEDDOWN`。
  - `command 3` 在所有状态都不触发切换；`2→2→3` 流程不适用。
- **StandUp Action（v0.0.6）**：`/rl_quadruped_controller/stand_up`，
  `control_input_msgs/action/StandUp`（空 Goal；feedback：`phase` waiting_down/damping/stand_up、
  `fsm_state`、`elapsed_sec`、`projected_gravity_z`、`joint_error`；result：`success` + `message`；
  cancel 支持；约 10 Hz feedback；同一时间 1 个 goal）。由 `RlQuadrupedController` 在
  `on_activate` 创建 action server（要求 `policy_models.stand` 存在），`on_deactivate` abort。
  按收到 goal 时的状态路由：
  - `FIXEDDOWN`：等 1.8 s dwell（已过则立即）→ `RL stand_up`；
  - `PASSIVE`（无 fall pending）：**先 `FIXEDDOWN` 安全趴下** → 1.8 s dwell → `RL stand_up`
    （启动时机器人可能仍站着，不能直接对站姿跑 getup）；
  - `PASSIVE`（fall pending）：接续阻尼到 0.6 s → `RL stand_up`；
  - `RL locomotion`：先 `PASSIVE` 阻尼 0.6 s → `RL stand_up`；
  - `RL stand_up`：goal reject/abort（不会并行第二个）。
  cancel → 回 PASSIVE 阻尼并 abort；`command 1` → PASSIVE、`command 2`（RL/PASSIVE）→
  FIXEDDOWN，并 abort 正在进行的 goal；`command 3/0` 不改状态。Action success 仅在 stand_up
  达到最短时间 + 门限并已自动切到 locomotion（主模型）时返回。
- **stand_up 模型 / 稳定门限**：`stand=stand_up`（IsaacLab `Go2-GetUp-Mixed`，
  `go2_getup_final.pt` iter 1800；TorchScript 含 210 维观测归一化；ONNX vs TorchScript max
  diff ≈4.8e-7；pytorch 版本亦验证）。观测 = `ang_vel(3)+gravity_vec(3)+dof_pos(12)+
  dof_vel(12)+actions(12)` × 5 帧 **term-major** 历史（210）；
  `action_scale=0.5`、clip ±5、`action_ema_alpha=0.6`（进入 stand_up 用当前关节位置初始化
  EMA）、kp=25/kd=0.5；torque limits hip/thigh 23.7、calf 45.43 N·m。
  训练侧 **按关节类型分组** joint_order（FL_hip…RR_calf）→ 控制器按腿顺序
  （`controller_joint_order`）由 `PolicyModelConfig` 做 name-based 双向 remap。
  `stand_up/config.yaml`：`auto_stand_to_rl: true`、`stand_complete_gravity_z: -0.90`、
  `stand_complete_joint_error: 0.35`、`stand_complete_hold_seconds: 0.30`。
  每 500 Hz tick 累计：`gz ≤ −0.90` 且 `mean|q−q_default| ≤ 0.35 rad` 连续 0.30 s，**并且
  stand_up phase 已运行 ≥ 1.8 s**（`PolicyState::min_dwell_ticks_`；不是 FSM dwell）→
  `StateRL::run()` 内 `stand_up_->exit()` → `locomotion_->enter()`（无 FSM 切换），随后
  Action success / `rl_phase=locomotion`。实测 stand_up→locomotion 约 **1.80 s**，
  joint error ≈0.09 rad、gz≈−1.0、零速度进入他模型。`auto_stand_to_rl:false` 时 gate 永不
  满足，Action 会一直等待（无超时/重试，已知问题）。训练成功门还包括高度/接触；当前只用
  gravity + 默认姿态误差这个可观测子集。
- **摔倒检测 → 阻尼 → stand_up 自动恢复（v0.0.6，仍默认开启）**：只在 `RL locomotion` phase；
  `command ≠ 1/2`、无进行中的 action goal、无 pending；IMU `projected_gravity_z > −0.5`
  连续 0.4 s → 清 command 与速度、切 `PASSIVE` 阻尼 0.6 s → `RL stand_up`（slot `stand`）→
  gate → `RL locomotion`（slot `rl`）。`command 1/2` 在阻尼中取消 pending；`FIXEDDOWN` /
  `RL stand_up` 中不检测摔倒。参数 `robot_control.yaml` 的
  `fall_recovery.{enabled,gravity_z_threshold,hold_seconds,damping_seconds}`。
  **没有 FIXEDSTAND、没有 Action goal/Result**（自动恢复直接用 fsm_state/rl_phase/日志观察）。
  无 base height/足端接触；仅姿态+时间；跳跃/爬楼可能误触；无失败重试/超时；真实物理摔倒
  未系统验收（强制阈值 −1.5 的环测试 + 一次误触发观察）。
- **边界**：`stand` 槽是进入 RL / StandUp Action / 摔倒恢复的必要条件；没有
  `stand` 槽的配置下 action server 不启动、RL 不可达（未做兼容 fallback）。`down` 仍无模型；
  `lin_vel` 无来源；无运行期模型热切换；其他 robot 描述包需补 `stand` 槽。
- `model_folder` 兼容：若没有 `policy_models.rl.folder` 而有 `model_folder`，controller 会把它
  当作 `rl` 槽并打 warning；新配置请用 `policy_models`。
- 没有运行时模型切换 topic / pending / preload 接口；所有需要的模型在启动时已加载到内存。
- **默认 ONNX**：`inference_backend: "onnx"` 为默认值（`robot_control.yaml` 与
  `RlQuadrupedController`/`PolicyModelConfig`/`RLModelManager` 的代码默认值均为 `onnx`）。
  `walk_natural`/`himloco`/`legged_gym`/`robot_lab` 的当前 `.pt` 已转换到 `config/onnx/<model>/`
  （opset 17，`observations` → `actions`），原 `.pt` 放在 `config/pytorch/<model>/`，
  `himloco.mnn` 在 `config/mnn/himloco/`；初始化时按所选类型 eager-load `config/onnx/`。
  Torch vs ONNX 同 seed 最大绝对误差：himloco 1.3e-6、legged_gym 2.4e-6、robot_lab 7.6e-6；
  `walk_natural.onnx` 由导出的 TorchScript 转换，同一输入对比 max abs diff ≤ 8.4e-7。
- 转换命令（isaaclab 环境；输入来自 `config/pytorch/<model>/`，输出到 `config/onnx/<model>/`）：
  ```bash
  python3 scripts/tools/convert_rl_policy.py \
    --input descriptions/unitree/go2_description/config/pytorch/legged_gym/policy.pt \
    --onnx  descriptions/unitree/go2_description/config/onnx/legged_gym/policy.onnx \
    --obs-dim 45
  # robot_lab 同理；himloco 的 obs-dim 为 270（history 6 × 45）
  # walk_natural：obs-dim 225（5 × 45），input-name observations，output-name actions
  ```

### 当前主运动模型 `walk_natural`（v0.0.8 接入；当前权重 v13，2026-12-29）

用户自训的 IsaacLab 3.1.0 任务 `Go2-Walk-Natural-Proprio`。**当前权重为 v13（iter 11743）**：
`go2_walk_natural_final.pt` 的 actor 权重与 `exported/policy.pt` 完全一致（maxdiff 0）；
部署用 `exported/policy.pt` → `config/onnx/walk_natural/walk_natural.onnx`（单文件 opset 17），
`config/pytorch/walk_natural/walk_natural.pt` 保留同源 TorchScript。旧版 walk_natural 权重已
覆盖、**不保留**；SHA-256、ONNX 转换与 v13 变更见
[walk_natural README](../../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)。

- 观测 5 帧 × 45 = 225，`history_order: term`，顺序
  `[ang_vel, gravity_vec, commands, dof_pos, dof_vel, actions]`；`commands` 原始无缩放
  （`lin_vel_scale=ang_vel_scale=dof_pos_scale=dof_vel_scale=1.0`）。
- `joint_order` 是 **per-leg FL, FR, RL, RR**，与 `controller_joint_order`/`joints` 相同（恒等映射）。
  训练日志：`Resolved joint names for the action term JointPositionAction: [FL_hip, FL_thigh, ...]`。
  **不要用 `stand_up` 的 type-major 顺序**（getup 强制 `joint_ordering=physx`；walk 任务
  `joint_ordering=null` 走 Newton 默认）。
- `action_scale=0.25`、`rl_kp=25`、`rl_kd=0.5`、无 action clip、无 EMA；
  `default_dof_pos=[0.1,0.8,-1.5, -0.1,0.8,-1.5, 0.1,0.8,-1.5, -0.1,0.8,-1.5]`。
- `stand_up` 仍是 type-major；两块模型的顺序由各自 manifest 映射，互不影响。
- MuJoCo probe（v13，`vx=0.5`、`vy=0`、`rz=0`、6 s，统一 Header+Twist 消息）：base x 位移
  **+2.018 m**（~0.336 m/s）、y +0.193 m、z 0.400→0.399 m，未跌倒；RL `commands` 观测就是
  `[twist.linear.x, twist.linear.y, twist.angular.z]`（vx/vy/rz），不再有轴翻转。
  **Webots v13 smoke（8 s，默认 sim time）PASS**（StandUp 成功，`vx=0.5` 8 s body_x 1.523 m；
  wall 回退 1.598 m；sim 下 stats 500/50/50 Hz、wall 回退 updates≈382–413 Hz、sampled/inference≈50 Hz）；
  低命令 v13（切换前 wall）：vx=0.4 0.737 m/6 s、vx=0.3 0.125 m/6 s、vx=0.2 后退，未验收；
  PS5 控制视频见
  [validation/v0.0.10](../../docs/validation/v0.0.10/README.md)。
- 来源、SHA-256、完整契约与限制见
  [../../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md](../../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)。
- 回退：把 `policy_models.rl.folder` 改回 `"himloco"`；himloco 资产仍在（legacy/backend tests）。

## `passive_only`（v0.0.8；无策略本体：只运行 PASSIVE）

给尚未有策略的本体（当前是 G1 29-DoF）使用的模式，避免为了启动一个硬件而伪造
`policy_models`：

```yaml
rl_quadruped_controller:
  ros__parameters:
    passive_only: true
    joints: [ ... ]            # 必须；N 个关节
    command_interfaces: [position, velocity, effort, kp, kd]
    state_interfaces: [position, velocity, effort]
    imu_name: imu_sensor
    imu_interfaces: [ ... ]
```

- 设置 `passive_only: true` 后：**不加载 `policy_models`**（不需要 `rl`/`stand`/`down` 槽，也不
  校验 `stand_pos`/`down_pos`）；`on_activate` 只创建 `StatePassive`，不创建 RL/FIXEDDOWN 状态
  和 StandUp action server；`update()` 只运行 PASSIVE、把 command 清 0 并维持 `fsm_state=passive`。
  `/control_input` 仍可订阅但命令被忽略；不会进入 FIXEDDOWN/RL/摔倒恢复。
- 硬件需要有可用的姿态接口；PASSIVE 输出 `kp=0, kd=1`，关节会因重力下垂（G1 会倒地，属预期）。
  硬件插件应在控制器接管前也处于安全被动阻尼（`HardwareUnitreeG1` 默认 kd=1）。
- Go2 默认 `passive_only: false`，三状态 FSM/StandUp/fall recovery 行为不变；G1 的完整配置与
  WSL eth4 说明见 [../../descriptions/unitree/g1_description/README.md](../../descriptions/unitree/g1_description/README.md)。

## `RLModelManager` API

头文件 `include/rl_quadruped_controller/model/RLModelManager.h`：

| 成员 | 说明 |
|---|---|
| `RLModelManager(root, joints, fallback_pos, slots, defaults...)` | 构造时 **eager load 全部 `slots`**；失败抛出带 slot/folder 的错误 |
| `availableModels()` | 扫描 `config/{onnx,pytorch,mnn}/`（及扁平目录）下含 `config.yaml` 的模型目录 |
| `slots()` | 已配置的 FSM 槽名（如 `["rl"]`） |
| `loadedModels()` | 已加载的唯一模型 folder（启动后全部驻留） |
| `hasSlot(slot)` | 是否配置/加载了某个 FSM 槽（controller 据此决定模型驱动或 PD fallback） |
| `modelForSlot(slot)` | 返回该 FSM 槽的 `shared_ptr<const LoadedPolicyModel>`；未知槽抛错 |

- 每个槽位持有自己的 `LoadedPolicyModel`（含独立 `InferenceBackend`），所以不同槽可同时用
  不同模型/后端；共享的 `RLModelManager` 放在 `CtrlComponent` 中，未来各 FSM 状态取自己的槽。
- 模型只加载一次；没有 unload/重载 API。`policy_models` 里未列出的模型不会加载。
- 每个槽位加载时 backend 优先级：`policy_models.<slot>.inference_backend` >
  模型 `config.yaml` 的 `inference_backend` > controller 全局 `inference_backend`；文件同理。

## 状态机文档（先看这个）

当前 **3 状态 FSM（`PASSIVE / FIXEDDOWN / RL`，无 FIXEDSTAND）**、RL 内部
`stand_up → locomotion` phase、完整 command 表、StandUp Action 路径、摔倒恢复逐 tick 判定，
以及 **Excalidraw 风格流程图**：
[`docs/state_machine/README.md`](../../docs/state_machine/README.md)
（可编辑图源：[diagrams/](../../docs/state_machine/diagrams/README.md)）。
本文下面只保留实现与运行细节；两边如有冲突，以代码 + 该状态机文档为准并同步修正。

## 无手柄手动控制：rqt 页面（v0.0.6 Action 版）

```bash
# 终端 1：常规启动 RL 控制栈（要求 policy_models.stand，默认 stand_up）
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
# 终端 2：打开 rqt 页（= ros2 run rqt_gui rqt_gui -s RlFsmControl）
bash scripts/run_rqt_control.sh
```

- 包：`commands/rqt_rl_fsm_control`（ament_python + rqt_gui_py + plugin.xml；也可从 rqt 菜单
  Plugins → Robot Control → RL FSM Control 添加）。说明见其 README。
- 页面：绿色 **「调用站立 StandUp Action」**（发 `/rl_quadruped_controller/stand_up` goal）、
  `阻尼 PASSIVE (command 1)`、`趴下 FIXEDDOWN (command 2)`、`停止移动 / 取消站立`、
  RL locomotion 速度 `vx/vy/rz`（标准 body twist）的发送/停止。**没有“进入 RL”按钮 / 没有一键 command 宏。**
- 状态反馈：`/rl_quadruped_controller/fsm_state`（`passive` / `fixed down` / `rl`）与
  `/rl_quadruped_controller/rl_phase`（`stand_up` / `locomotion` / 空）；on_activate +
  每次变化 + 5 Hz，`transient_local` QoS。页面状态条合并显示两者。
- Action feedback/result 显示在状态行和日志：`waiting_down → stand_up`；gate 满足后自动
  `locomotion`；success 后页面允许速度按钮（`rl_phase=locomotion` 且无 pending）。
- 实测（MuJoCo）：从 PASSIVE 点击 Action 按钮 → `PASSIVE → FIXEDDOWN → 1.8 s dwell →
  RL stand_up → 1.8 s → RL locomotion`，action success，页面当前显示「RL · locomotion 主运动模型
  （walk_natural）」；v0.0.6 历史截图 `docs/validation/v0.0.6/rqt_standup_action.png` 当时显示的是
  himloco。另实测 action check
  from FIXEDDOWN / RL locomotion、cancel、自动摔倒恢复（详见 v0.0.6 验证记录）。
- 没有 `FIXEDSTAND`、没有 `fixed stand` 状态字符串；`command 3` 不再使用。自动摔倒恢复
  不经过 Action，但页面同样用 fsm_state/rl_phase 显示。

### 随机摔倒姿态演示

```bash
bash scripts/run_random_pose_demo.sh   # 生成 3 个随机摔倒姿态并逐个调用真实 StandUp Action
```

- 生成器 `scripts/tools/gen_fallen_pose_scene.py`：随机基座 roll/pitch/yaw + x/y/z +
  12 个关节角（seed `20261227 + 101·i`）；场景用 MuJoCo keyframe 0 表示姿态。
- `scripts/tools/random_pose_standup_demo.py`：控制器先 normal scene → FIXEDDOWN → StandUp →
  RL locomotion，再把仿真场景换成随机姿态、GUI `Load key` 载入 key 0、立即发 StandUp Action：
  `RL locomotion → PASSIVE 阻尼 0.6 s → RL stand_up → 自动 RL locomotion`。
- 结果：3/3 成功；每次 2.41 s；交接 `gz −0.99 ~ −1.00`、`mean|q−q0| 0.082–0.103 rad`；
  成功后 2.2 s 无复倒；默认门限未放宽（0.35）。另 8 个 near-down/default-tilt keyframe 样本
  也全部成功（共 11/11 有效样本）。视频/分镜/指标：`docs/validation/v0.0.6/README.md` §6。
- **是 keyframe 姿态注入，不是真实随机推倒动力学**；任意姿态/楼梯/高台/真机仍未验收。
  MuJoCo 的 hinge 实际角度是 `qpos − ref`，不能用 joint `ref` 设置初始关节角；随机姿态高度
  可能穿地，必要时 `--lift`。详见验证记录 §6.3。

## 构建 / 运行 / 测试

```bash
source scripts/env.sh
bash scripts/build.sh
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false

bash scripts/run_rl_pipeline_probe.sh
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
bash scripts/run_tests.sh -m "not integration"   # 含 header/assets/static 契约
```

当前验证：Build 12 packages 成功（v0.0.6 验收时 10；v0.0.7 Webots；v0.0.8 G1 description）；`test_model_manager` 8 cases
（含 4-DOF 动态关节数/配置不匹配拒绝、stand_up 类型分组 joint_order/term 历史/EMA/自动交接配置断言）、
`test_policy_state` **4 cases**（含 StandUpIsInternalPhase / NoFixedStandTarget）、observation 6 cases、
`rl_inference` 20 cases（共 7 gtest 套件/**38 cases**）；静态 20 passed；colcon 45 tests 通过。
G1 的 `passive_only` 静态契约与 MuJoCo passive smoke 见
[../../descriptions/unitree/g1_description/README.md](../../descriptions/unitree/g1_description/README.md)。
PS5 DualSense 手柄（L2+X 状态相关站立/趴下：PASSIVE/FIXEDDOWN→StandUp、RL→FIXEDDOWN；摇杆
vx/vy/rz）见 [../../docs/joystick/ps5_joystick_contol.md](../../docs/joystick/ps5_joystick_contol.md)。
默认 probe（v0.0.8：`configured slots: [rl=walk_natural, stand=stand_up]`，ONNX）：
`passive → fixed down → StandUp Action → RL stand_up → RL locomotion`（无 `fixed stand`）；
RL 阶段 500 Hz updates / 50 Hz inference / 300 次推理；stand_up→locomotion 实测 **1.80 s**；
walk_natural 当前 v13 前向 0.5 m/s 6 s：base x +2.018 m（~0.336 m/s）、z 0.400→0.399 m、
无跌倒（`rt/sportmodestate` 只读实测）；Webots v13 smoke 8 s PASS（body_x 1.523 m，默认 sim time；
500/50/50 Hz sim；wall 回退 1.598 m）；v0.0.10 时间源切换后 MuJoCo wall 回归 6 s 1.999 m（墙钟）；
PS5 控制视频见 [validation/v0.0.10](../../docs/validation/v0.0.10/README.md)；
下面 v0.0.6 的 himloco/probe 历史结果保留作回归基线；
Action from FIXEDDOWN 1.8 s、from PASSIVE（安全路线 FIXEDDOWN→dwell→stand_up）约 3.7 s、
from RL locomotion 先 0.6 s damping；cancel 回 PASSIVE 并返回 canceled；强制阈值 −1.5 的
自动摔倒恢复循环 `RL locomotion → Fall detected → PASSIVE → RL stand_up → RL locomotion`
通过；rqt 点击 StandUp 按钮实机成功；随机摔倒姿态演示 3/3（公开视频）+ 8 个补充 keyframe
样本全部成功（11/11，默认门限）。完整记录：
[`docs/validation/v0.0.6/README.md`](../../docs/validation/v0.0.6/README.md)。
未验收/限制：`down` 未配置（FIXEDDOWN 用 PD 轨迹）；随机 keyframe 姿态演示 11/11 成功，
但真实随机推倒/任意极端姿态/楼梯/慢速平稳/真机未验证；stand_up gate 只用 gravity + 默认姿态
（无高度/足端接触）；Action 无超时/重试；`stand` 槽必需（无 stand 槽时 RL 不可达）；没有
FIXEDSTAND fallback；`lin_vel` 观测/Estimator safety 不提供；无运行时 unload/reload/backend
切换；其它 model_folder 转换未验证。
完整问题/风险见 [docs/state_machine/README.md](../../docs/state_machine/README.md) §9 与
[todo.md](../../todo.md)。
