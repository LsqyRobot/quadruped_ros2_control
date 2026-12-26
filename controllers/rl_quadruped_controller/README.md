# RL Quadruped Controller

Unitree Go2 的 RL 控制器插件（`rl_quadruped_controller/LeggedGymController`），由
`controller_manager` 加载。当前 `v0.0.5` 重点是**按 FSM 槽位一次性加载多策略模型** +
**翻身站立模型部署**：

- `robot_control.yaml` 的 `policy_models.<fsm_slot>` 声明每个 FSM 状态需要哪些策略
  （默认 `rl=himloco`、`stand=stand_up`；`down` 未配置，仍走旧 PD）；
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
  （兼容旧布局：`config/<folder>/` 扁平目录仍可作为 fallback。）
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
| `model_name` | 是 | 默认策略文件名（如 `himloco.pt`）；ONNX/MNN 且 `inference_model` 为空时自动用同 stem 的 `.onnx`/`.mnn` |
| `inference_backend` | 否 | 可选 manifest 覆盖（`torch`/`onnx`/`mnn`）；一般由 robot_control 的 slot/global 决定；优先顺序 slot > manifest > global |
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
| `action_ema_alpha` | 否 | 动作目标一阶 EMA α∈(0,1]，缺省 1（关闭）；进入 state 时从当前关节位置初始化；getup 0.6 |
| `history_order` | 否 | 缺省 `time`（整帧历史，himloco）；`term` = IsaacLab `history_order=term`（每 term 历史连续；getup） |
| `controller_joint_order` | 否 | 控制器默认关节顺序（当前 Go2: FL, FR, RL, RR 按腿）；缺省=robot_control `joints`，校验为关节名的排列 |
| `auto_stand_to_rl` / `stand_complete_*` | 否 | STAND→RL 自动交接（getup 用）：gravity z 阈值、默认姿态平均误差阈值、持续时间；缺省关闭 |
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
    # 启动时一次性加载全部槽位；folder=<robot_pkg>/config/<inference_type>/<folder>
    policy_models:
      rl:
        folder: "himloco"
        # 可选 per-slot 覆盖（优先于模型 config.yaml / 全局默认）：
        # inference_backend: "pytorch"  # onnx | pytorch(torch) | mnn；仅初始化时生效
        # inference_model: "himloco.onnx"
      # 翻身站立：训练好的 IsaacLab Go2-GetUp-Mixed 策略 (go2_getup_final.pt)
      stand:
        folder: "stand_up"
        # config.yaml: 42×5 term-major 历史、按关节类型分组的 joint_order、
        # action_scale=0.5 / EMA α=0.6、auto_stand_to_rl=true...
      # down 未配置：暂无趴下策略，FixedDown 保留旧 PD；如提供模型可加：
      # down:
      #   folder: "down_policy"
    update_rate: 500
    observation_rate_hz: 500.0
    inference_rate_hz: 50.0
    observation_queue_size: 100
    # RL 摔倒恢复：受阻 -> PASSIVE 阻尼 -> FIXEDSTAND(stand_up) -> RL
    fall_recovery:
      enabled: true
      gravity_z_threshold: -0.5   # projected gravity z > 此值视为倒（直立=-1）
      hold_seconds: 0.4
      damping_seconds: 0.6
    inference_backend: "onnx"    # 全局推理类型（v0.0.5 起默认 onnx）；仅初始化时生效
    inference_model: ""          # 没有 per-slot/模型覆盖时的默认文件；空=自动
```

- **初始化**：`RlQuadrupedController::on_init` 动态发现并读取所有
  `policy_models.<slot>.{folder,inference_backend,inference_model}`；`on_configure` 构造
  `RLModelManager`，按初始化时选定的推理类型解析 `config/<type>/<folder>/`，
  **一次性加载所有槽位**；任一模型失败则 `on_configure` 返回 ERROR。**默认类型是 `onnx`**；
  选 `onnx`/`mnn` 时默认加载同 stem 的 `.onnx`/`.mnn`，选 `pytorch`/`torch` 时加载 `.pt`。
  backend/type 只在初始化和启动时读取一次，没有运行时切换。
- **切换 / 模型驱动的 FixedStand、FixedDown（第一版）**：由 FSM 状态自己绑定槽位实现。
  `StateRL` 绑定 `rl` 槽；若 `policy_models.stand` 存在，`FixedStand` 状态构造为
  `PolicyState(FIXEDSTAND, slot="stand", PolicyTransition::STAND)`；若 `policy_models.down`
  存在，`FixedDown` 构造为 `PolicyState(FIXEDDOWN, slot="down", PolicyTransition::DOWN)`；
  否则回退旧 PD `StateFixedStand`/`StateFixedDown`。配置后切换模型即切换 FSM 状态，
  状态进入/退出会启动/停止该状态自己的 50 Hz 推理线程并清空 history/队列。
  - **默认 `stand=stand_up`**（v0.0.5）：FixedStand 进入后加载 `config/onnx/stand_up/policy.onnx`
    （IsaacLab `Go2-GetUp-Mixed` 翻身站立策略，`go2_getup_final.pt` iter 1800；导出 TorchScript
    自带 210 维观测归一化）。观测 = `ang_vel(3)+gravity_vec(3)+dof_pos(12)+dof_vel(12)+actions(12)`
    per frame × 5 帧历史（**term-major**，每 term 5 帧连续 oldest→newest，共 210）；
    `action_scale=0.5`、clip ±5、`action_ema_alpha=0.6`（进入 state 时用当前关节位置初始化
    EMA，再按 α 跟踪目标，匹配训练 `SmoothJointPositionAction`）；kp=25/kd=0.5；
    torque limits hip/thigh 23.7、calf 45.43 N·m。`down` 未配置，FixedDown 仍是旧 PD。
  - **训练侧/控制器侧关节顺序 remap**：控制器 `joints` 为 FL, FR, RL, RR **按腿**顺序
    （见 `controller_joint_order`）；训练侧（`scripts/inspect_env.py` 确认）为 **按关节类型
    分组**顺序：`FL_hip, FR_hip, RL_hip, RR_hip, FL_thigh, FR_thigh, RL_thigh, RR_thigh,
    FL_calf, FR_calf, RL_calf, RR_calf`。`config.yaml` 的 `joint_order` 写训练侧顺序；
    `PolicyModelConfig` 用 joint 名称生成 `model_to_robot`/`robot_to_model`，对 dof_pos、
    dof_vel、actions、default_dof_pos、kp/kd、clip、target 做双向 remap；`controller_joint_order`
    显式记录控制器默认顺序并校验其为机器人关节的排列。
  - **站立结束 → himloco 自动接管**：`stand_up` manifest 设 `auto_stand_to_rl: true`；
    进入 STAND 后约 1.8 s dwell 结束，且连续 0.30 s 同时满足 projected gravity z ≤ −0.90
    与 mean |q − q_default| ≤ 0.35 rad，则自动切到 RL（`rl` ≈ himloco）；command 1/2/3 仍可
    随时覆盖（1→PASSIVE、2→FIXEDDOWN、3→RL）。这是训练成功门（g_z、高度、足端接触）中
    当前控制器**可观测的子集**：没有 base height/contact 观测，因此用关节默认姿态误差
    补充防止“躺平也满足 g_z”的误判；未验证任意倾倒/楼梯/慢速平稳/真机。
  - 模型状态沿用旧 PD 状态的 dwell 语义：进入 `STAND`/`DOWN` 后约 **1.8 s** 内不接受模式切换
    （防止 down 后立刻被同一按键切回），之后按 command 映射：
    - `STAND`: 1→PASSIVE，2→FIXEDDOWN，3→RL，默认 FIXEDSTAND；
    - `DOWN`: 1→PASSIVE，2→FIXEDSTAND，默认 FIXEDDOWN（进入时清 command=0，与旧 FixedDown 一致）；
    - `RL`: 1→PASSIVE，2→FIXEDDOWN，默认 RL。
  - 这些状态共用同一套 500 Hz 观测/50 Hz 推理与 `joint_order` 适配。默认 `rl` 用 himloco、
    `stand` 用 stand_up、`down` 走旧 PD fallback。
  - **部署边界**：getup 策略只做了 MuJoCo 中从固定趴下姿态 → 自动翻身站立 → 自动切 himloco
    的链路验证（站立阶段关节平均误差从 ~0.6 降到 ~0.09 rad，gravity z≈−1.0，1.8 s dwell 后
    自动切 RL）；未在 MuJoCo 复现任意倾倒/侧躺/楼梯等全部训练场景，也未做真机验证；
    `down` 仍无模型。`stand_up` 的 ONNX vs TorchScript max diff ≈4.8e-7。
- **摔倒检测 → 阻尼 → stand_up 自动恢复（v0.0.5）**：`RL` 状态持续检测 IMU 投影重力
  `projected_gravity_z`；若 `z > fall_recovery.gravity_z_threshold`（默认 −0.5，约倾斜 >60°）
  连续 `hold_seconds`（默认 0.4 s，防跳跃/短暂倾斜误触），则：
  1. 立即退出 RL，进入 **PASSIVE 阻尼模式**（`StatePassive`: kp=0、kd=1、command 清 0）；
  2. 阻尼 `damping_seconds`（默认 0.6 s）后**自动调用 stand_up 模型**（`FIXEDSTAND`，PolicyState
     `stand` 槽，`config/onnx/stand_up/policy.onnx`）；
  3. stand_up 达到直立+默认姿态门限后按既有逻辑自动切回 `RL`（himloco）。
  检测只在 `RL` 状态生效；`command 1`（主动 passive）/`command 2`（主动 down）仍可覆盖并取消
  自动恢复。参数在 `robot_control.yaml` 的 `fall_recovery.{enabled,gravity_z_threshold,
  hold_seconds,damping_seconds}`（均可调，`enabled: false` 关闭）。注意：当前没有 base height/
  足端接触观测，只用姿态+持续时间检测；爬楼/跳高台等大幅姿态技能若误触，可降低阈值或关闭；
  未做真实摔倒的 MuJoCo 物理验证（用阈值 −1.5 的强制触发测试验证了完整状态机环）。
- 旧配置兼容：若没有 `policy_models.rl.folder` 而存在旧 `model_folder`，controller 会把它当作
  `rl` 槽并打 warning（gazebo.yaml 等旧文件适用）。新配置请用 `policy_models`。
- 没有运行时模型切换 topic / pending / preload 接口；所有需要的模型在启动时已加载到内存。
- **默认 ONNX**：v0.0.5 起 `inference_backend: "onnx"` 为默认值（`robot_control.yaml` 与
  `RlQuadrupedController`/`PolicyModelConfig`/`RLModelManager` 的代码默认值均为 `onnx`）。
  `himloco`/`legged_gym`/`robot_lab` 的当前 `.pt` 已转换到 `config/onnx/<model>/`（opset 17，
  `observations` → `actions`），原 `.pt` 放在 `config/pytorch/<model>/`，`himloco.mnn` 在
  `config/mnn/himloco/`；初始化时按所选类型 eager-load `config/onnx/`。Torch vs ONNX 同 seed
  最大绝对误差：himloco 1.3e-6、legged_gym 2.4e-6、robot_lab 7.6e-6。
- 转换命令（isaaclab 环境；输入来自 `config/pytorch/<model>/`，输出到 `config/onnx/<model>/`）：
  ```bash
  python3 scripts/tools/convert_rl_policy.py \
    --input descriptions/unitree/go2_description/config/pytorch/legged_gym/policy.pt \
    --onnx  descriptions/unitree/go2_description/config/onnx/legged_gym/policy.onnx \
    --obs-dim 45
  # robot_lab 同理；himloco 的 obs-dim 为 270（history 6 × 45）
  ```

## `RLModelManager` API

头文件 `include/rl_quadruped_controller/model/RLModelManager.h`：

| 成员 | 说明 |
|---|---|
| `RLModelManager(root, joints, fallback_pos, slots, defaults...)` | 构造时 **eager load 全部 `slots`**；失败抛出带 slot/folder 的错误 |
| `availableModels()` | 扫描 `config/{onnx,pytorch,mnn}/`（及旧扁平目录）下含 `config.yaml` 的模型目录 |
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

当前 4 状态 FSM（`PASSIVE / FIXEDDOWN / FIXEDSTAND / RL`）、完整 command 转移表、
`stand_up` 自动交接门限、摔倒检测/阻尼恢复的逐 tick 判定，以及 **Excalidraw 风格流程图**：
[`docs/state_machine/README.md`](../../docs/state_machine/README.md)
（可编辑图源在 [`docs/state_machine/diagrams/`](../../docs/state_machine/diagrams/README.md)）。
本文下面只保留实现与运行细节；两边如有冲突，以代码 + 该状态机文档为准并同步修正。

## 无手柄手动控制：rqt 页面（v0.0.5）

没有手柄时用自定义 rqt 页面手动走 FSM / 调用 stand_up：

```bash
# 终端 1：常规启动 RL 控制栈（示例）
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
# 终端 2：打开 rqt 页（= ros2 run rqt_gui rqt_gui -s RlFsmControl）
bash scripts/run_rqt_control.sh
```

- 包：`commands/rqt_rl_fsm_control`（ament_python + rqt_gui_py + plugin.xml；
  也可从 rqt 菜单 Plugins → Robot Control → RL FSM Control 添加）。说明见其 README。
- 页面按钮：**一键翻身站立**、阻尼 PASSIVE(1)、趴下 FIXEDDOWN(2)、进入 RL(3)、停止/取消宏；
  以及 RL 速度 `ly/lx/rx` 的发送与停止。按钮发布 `/control_input`。
- 「一键翻身站立」是**状态驱动宏**：RL→发 1 等 passive；PASSIVE→发 2 等 fixed down；
  fixed down 保持 2 s（等 1.8 s dwell）→ 发 2 → fixed stand（stand_up 模型）→ 立即释放
  command=0 → stand_up 门限满足后自动切 RL（himloco）。任何阶段可点“停止/取消宏”。
- 控制器新增状态反馈 topic：`/rl_quadruped_controller/fsm_state`
  （`std_msgs/msg/String`，data=`passive`/`fixed down`/`fixed stand`/`rl`；on_activate、
  每次切换发布，并以 5 Hz 刷新；transient_local QoS，页面晚打开也能拿到当前状态）。
- 实测（MuJoCo，默认 fall_recovery 开启）：页面初始显示 PASSIVE；点击「一键翻身站立」后
  控制器日志 `passive→fixed down→fixed stand→rl`，页面状态条与日志同步显示 RL，截图见
  `docs/validation/v0.0.5/rqt_rl_fsm_control.png`。手动点按阻尼/趴下/进入 RL 的逻辑与
  一键宏共用同一套状态/命令映射；速度指令仅在 RL 发送。
- 自动摔倒恢复（见上）不依赖此页面；若在宏执行中外部 fall recovery 触发，宏超时会发
  command=0 退出，重新点击即可。

## 构建 / 运行 / 测试

```bash
source scripts/env.sh
bash scripts/build.sh
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false

bash scripts/run_rl_pipeline_probe.sh
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
bash scripts/run_tests.sh -m "not integration"   # 含 header/assets/static 契约
```

当前验证：Build 10 packages 成功（无 warning）；静态 17 passed；
rqt 页：`rqt_gui --list-plugins` 发现 `rqt_rl_fsm_control.fsm_control.RlFsmControl`；
MuJoCo 实机点击「一键翻身站立」日志 `passive→fixed down→fixed stand→rl` 通过、页面状态
同步为 RL。`test_model_manager` 7 cases
（含 getup 类型分组 joint_order/term 历史/EMA/自动交接配置断言）、`test_policy_state` 3 cases、
observation 6 cases（含 term-major history）、`rl_inference` 20 cases（共 7 gtest 套件/36 cases）；
默认 RL probe：`configured slots: [rl=himloco, stand=stand_up]`，加载
`config/onnx/stand_up/policy.onnx` → fixed down（PD）→ fixed stand（getup）→ 自动 RL
（himloco）；站立阶段 500/50 Hz 推理；getup ONNX vs TorchScript max diff 4.8e-7；
`stand_up` 的 pytorch 版本也已验证；ONNX 默认、pytorch/mnn 类型选择实跑通过；
临时把 `fall_recovery.gravity_z_threshold` 设为 −1.5（强制“永远倒下”）实测状态机环通过：
`RL → Fall detected → PASSIVE(0.6s) → FIXEDSTAND(stand_up) → 自动 RL → …`，恢复后 stand_up
仍能正常起立并切 himloco；默认阈值实跑 himloco 前进未误触。完整 pytest 29 passed（guide 回归）。
演示录屏：
[`docs/validation/v0.0.5/go2_getup_standup_demo.mp4`](../../docs/validation/v0.0.5/go2_getup_standup_demo.mp4)
（fixed down → stand_up 翻身起立 → 自动切 himloco → 前进）。

未验收/限制：`down` 仍为旧 PD（无趴下策略）；getup 只验证了从固定趴下姿态起身→自动切
himloco，未验证任意倾倒/侧躺/楼梯/慢速平稳性与真机；自动交接只用 gravity + 默认姿态
（没有 base height/足端接触观测）；策略质量/长时稳定性；`lin_vel` 观测/Estimator safety 回退
不提供；无运行时 unload/reload/backend 切换；其它 model_folder 转换未验证。
