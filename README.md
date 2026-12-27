# Quadruped ROS2 Control

> **智能体接手**：先看 [`AGENTS.md`](AGENTS.md)（工程入口、构建/测试、当前状态机约束、协作/评审约定；[`AGENT.md`](AGENT.md) 为同名入口）。

> **状态机与流程图（Excalidraw 风格，v0.0.6 当前设计）**：
> [`docs/state_machine/README.md`](docs/state_machine/README.md) — **3 状态（PASSIVE / FIXEDDOWN / RL，无 FIXEDSTAND）**、
> RL 内部 `stand_up → locomotion` phase、StandUp Action、自动摔倒恢复、rqt/Action 时序，以及可编辑的
> `.excalidraw` 源文件（[diagrams/](docs/state_machine/diagrams/)）。

> **日志约定（v0.0.4 起）**：生成的 `.log` / `.typescript` 原始日志不再入库（已加入 `.gitignore`）；`docs/validation/` 只保留 README、JSON、stats/measurements 等摘要。历史记录中以代码字体出现的 `.log` 文件名是当时的原始日志名，对应文件已移除；运行脚本可在本地 `build/` 重新生成。

## 演示：随机摔倒 → StandUp Action 站起（v0.0.6）

[![Go2 随机摔倒后由 StandUp Action 站起（GIF 预览）](docs/validation/v0.0.6/go2_random_fall_standup_preview.gif)](docs/validation/v0.0.6/go2_random_fall_standup_demo.mp4)

▶ [完整视频 MP4（15 s · 960×784 · 1.9 MB）](docs/validation/v0.0.6/go2_random_fall_standup_demo.mp4)
· [分镜 contact sheet](docs/validation/v0.0.6/go2_random_fall_standup_contact_sheet.jpg)
· [实测指标 JSON](docs/validation/v0.0.6/random_fall_standup_metrics.json)
· [完整验证记录](docs/validation/v0.0.6/README.md)

- **随机生成 3 个摔倒姿态**：`roll/pitch/yaw`（−73°/−9°/+124°、−158°/+23°/+86°、
  +106°/+26°/−43°）、基座位置/高度与 12 个关节角均由固定种子 `20261227 + 101·i` 随机采样
  （`scripts/tools/gen_fallen_pose_scene.py`），不是把机器人摆到固定趴下姿态。
- **每段调用同一个 StandUp Action**：控制器处于 `RL locomotion` 时，仿真器把场景重置为
  随机摔倒姿态（keyframe 0，经 MuJoCo GUI `Load key` 载入）并立即发
  `/rl_quadruped_controller/stand_up`：`RL locomotion → PASSIVE 阻尼 0.6 s → RL stand_up
  → 自动 RL locomotion`（主模型 himloco）。`fsm_state` 始终是 `rl`，**没有 FIXEDSTAND**。
- **结果**：3/3 成功；每次 Action 2.41 s；交接时 `gz −0.99 ~ −1.00`、
  `mean|q−q0| 0.082–0.103 rad`；Action 成功后保持 2.2 s 无 `Fall detected` / 无复倒。
  **门限没有为演示放宽**（`gz ≤ −0.90`、`mean|q−q0| ≤ 0.35 rad` 持续 0.30 s + stand_up
  phase 最短 1.8 s）。
- 另有 8 个补充随机样本（near-down/default-tilt keyframe，同一默认门限）在 MuJoCo 中也全部
  恢复成功；完整列表与限制见 [docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)。
- 复现（WSLg + xdotool；生成 3 个场景并逐个走完整控制器+Action 流程）：
  ```bash
  bash scripts/run_random_pose_demo.sh
  ```
- 以上是 **MuJoCo 仿真样例**，不等于任意摔倒姿态/真实碰撞动力学/真机安全；视频拍摄用
  keyframe 注入而非真实推倒（详见验证记录的“方法与限制”）。

**v0.0.4 · WSL2 / Ubuntu 22.04 · ROS2 Humble · MuJoCo 4.2.0 · Conan 2**

这是 [`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control)
的 fork。`v0.0.1` 已把 **Unitree Go2 + MuJoCo + ros2_control + unitree_guide_controller**
在 WSL2 + ROS2 Humble 下跑通；`v0.0.2` 在最新 `main`（`v0.0.1` 合并后）上继续完成：

- **MuJoCo 3.3.3 → 4.2.0** 升级（含 unitree_mujoco 兼容补丁与模型对比验证）；
- **Conan 2 管理外部 native 依赖**（`mujoco/4.2.0`、`unitree_sdk2` + bundled CycloneDDS）；
- **完整 pytest 测试套件**（17 项静态/契约 + 12 项 MuJoCo 4.2.0 实机集成，共 29 项）；
- **controller_manager 默认改用 SingleThreadedExecutor**：仓库内 `quadruped_control_node`
  （基于 controller_manager 2.54.4 官方 `ros2_control_node`），`control_executor:=multi`
  可回退；新增 1 行/秒 CPU 监控与 single/multi A/B 基准；
- **默认关节顺序统一为 FL, FR, RL, RR**（原 guide 为 FR, FL, RR, RL）：
  Go2 xacro / `ros2_control` 接口 / guide `joints`、`down_pos`、`feet_names` /
  `foot_force` 与控制器内部数组全部对齐；硬件按 joint 名映射 Unitree SDK 线序。详见 §1.4；
- 修复集成测试暴露的 TROTTING 步态相位/yaw 指令状态残留问题，并更新文档与验证记录。

`v0.0.2` 已合并到 `main@5b95fd5`。`v0.0.3` 在最新 main 上继续完成：

- **单命令启动 MuJoCo + 任意控制器插件**：`ros2 launch <controller> mujoco.launch.py
  pkg_description:=go2_description` 现在默认同时拉起外部 `unitree_mujoco`、控制器栈与
  可选 RViz；三个控制器包共享 `quadruped_bringup`，`start_sim:=false` 可接已有仿真器。
- **RL 本体观测 → 50 Hz 推理流水线**：500 Hz 更新 `ProprioceptiveObservation`
  有界队列（默认 100 帧），独立 50 Hz 带锁采样线程推入推理队列，50 Hz 推理线程
  消费；`ObservationQueue<T>` / `ObservationSource` / `ObservationHistory` 支持未来
  不同频率的视觉观测源。
- **推理后端抽象 `rl_inference`**：纯虚 `InferenceBackend` + `Tensor`/`InferenceRequest`/
  `InferenceResult`；`torch`（TorchScript）、`onnx`（ONNX Runtime 1.18.1）、`mnn`
  （MNN 3.0.0）可选编译/加载，在 `robot_control.yaml` 的 `inference_backend` 选择。
- **500 Hz 频率统一**：实测 v0.0.2 的 IMU 发布实为 1000 Hz（controller_manager 1000 +
  MuJoCo bridge 硬编码 1 ms）；v0.0.3 将 controller_manager/guide/RL `update_rate`
  统一为 500，unitree_mujoco LowState bridge 增加 `bridge_rate_hz` 配置/`--bridge_rate`
  （默认 500），实测 IMU 与 `/joint_states` 均约 500 Hz。

> **v0.0.3 状态（2026-12-26，追加）**：pytest **29 passed**（约 4 分钟）与 smoke
> **20 / 20 PASS**（34.7 s，IMU 501.3 Hz、/joint_states 505.8 Hz）；
> RL 流水线实测 updates=500.0 Hz、sampled/inference≈50 Hz；`rl_inference` gtest 4/4、
> observation pipeline gtest 5/5。详见 [docs/validation/v0.0.3/README.md](docs/validation/v0.0.3/README.md)。

> **v0.0.2 状态（2026-12-26，含 executor / joint-order 追加；历史基线）**：`bash scripts/run_tests.sh` **29 passed**；
> `bash scripts/verify_mujoco_sim.sh` **20 / 20 PASS**；`bash scripts/conan_verify.sh` **PASS**。
> 默认 SingleThreadedExecutor 的 CPU 实测见 §1.3：线程数 45→22，但 CPU 基本持平。
> 默认关节/腿顺序为 **FL, FR, RL, RR**（§1.4）。
> 验证环境：WSL2 Ubuntu 22.04.5 + ROS2 Humble + MuJoCo 4.2.0 + Conan 2.36.0。
>
> 本次仍只验收 **Go2 + unitree_mujoco + unitree_guide_controller**。
> OCS2 / RL / Gazebo / 其他机型 / 真实 Go2 未适配、未验收。
> 已知边界（TROTTING 大步/长时输入偶发失稳、启动瞬态、Conan 适用范围）见下文与
> [todo.md](todo.md)；版本摘要见 [version.txt](version.txt)。
> 详细实测见 [`docs/validation/v0.0.2/`](docs/validation/v0.0.2/README.md)，
> Conan 专项说明见 [`conan/README.md`](conan/README.md)。

<p align="center">
  <img src="docs/images/v0.0.1-01-passive.webp" width="32%" alt="Go2 PASSIVE">
  <img src="docs/images/v0.0.1-02-fixed-stand.webp" width="32%" alt="Go2 FIXEDSTAND">
  <img src="docs/images/v0.0.1-03-trotting.webp" width="32%" alt="Go2 TROTTING">
</p>
<p align="center"><sub>v0.0.1 既有截图（WSLg，2026-12-25）；v0.0.2 升级 MuJoCo 4.2.0 后未重新截图，界面/模型一致</sub></p>

## 0. v0.0.3 本轮迭代（单命令启动 / RL 观测与推理抽象 / 500 Hz 统一）

基线：`main@5b95fd5`（v0.0.2 已合并）；分支 `v0.0.3`；完整实测见
[`docs/validation/v0.0.3/`](docs/validation/v0.0.3/README.md)。

### 0.1 一条命令启动 MuJoCo + 控制器（当前验证：guide / RL；OCS2 可选）

```bash
source scripts/env.sh
ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description
# 纯强化（当前 RL 重点）：
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description
# 无手柄手动操作（另开终端；rqt 页：调用站立 StandUp Action / 阻尼 / 趴下 / 速度）：
bash scripts/run_rqt_control.sh
# OCS2 模块保留可选入口；但不在当前验证流程里，本机缺依赖、未构建/未实跑：
# ros2 launch ocs2_quadruped_controller mujoco.launch.py pkg_description:=go2_description

# 已有仿真器在跑时（测试/手动排障）：
ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description start_sim:=false
# 无头：
ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
```

- guide / RL / OCS2 的 `<controller>/launch/mujoco.launch.py` 都是 [`libraries/quadruped_bringup`](libraries/quadruped_bringup/README.md)
  的薄包装（OCS2 为可选 legacy 接入，不在当前验证流程）；真正的共享 launch 启动外部
  `unitree_mujoco`、`robot_state_publisher`、controller_manager、`joint_state_broadcaster`、
  `imu_sensor_broadcaster`、所选 controller 插件与可选 RViz。**只 spawn 所选 controller**；
  `robot_control.yaml` 保留全部 controller type/参数注册（OCS2 只有被显式选择时才可能启动）。
  当前回归/验证只启动 **guide 与 RL**，不运行 OCS2。
- **无手柄 rqt 控制页（v0.0.6 Action 版）**：`bash scripts/run_rqt_control.sh`（等价于
  `ros2 run rqt_gui rqt_gui -s RlFsmControl`）打开 `commands/rqt_rl_fsm_control` 的自定义页面。
  绿色按钮发送 **StandUp Action** `/rl_quadruped_controller/stand_up`
  （`control_input_msgs/action/StandUp`，带 feedback/result/cancel）；controller 在 RL 内部先跑
  stand_up（slot `stand`），稳定后自动切主运动模型 slot `rl`（当前 himloco）。页面订阅
  `/rl_quadruped_controller/fsm_state`（`passive` / `fixed down` / `rl`）与
  `/rl_quadruped_controller/rl_phase`（`stand_up` / `locomotion`）；另有阻尼/趴下/取消站立与
  RL locomotion 速度。**没有 FIXEDSTAND，也没有“进入 RL”按钮 / 旧一键宏**；详见
  [`commands/rqt_rl_fsm_control/README.md`](commands/rqt_rl_fsm_control/README.md)。
- 默认 `start_sim:=true`、`bridge_rate_hz:=500`、`sim_startup_delay:=3.0`；
  先起仿真器，等待 3 s 后再起控制栈。参数：`pkg_description`、`controller`、
  `start_sim`、`sim_robot`、`sim_domain_id`、`sim_interface`、`bridge_rate_hz`、
  `sim_startup_delay`、`use_rviz`、`control_executor`。
- guide 仍使用仓库内 `quadruped_control_node --executor single|multi`；
  OCS2/RL 仍用 stock `controller_manager/ros2_control_node`（OCS2 仅保留入口，当前不验收）。
- `bash scripts/run_control.sh` 现在也自动起仿真器（无需先开 `run_mujoco.sh`）；
  `scripts/run_mujoco.sh` 仅用于独立调试仿真器/测试。键盘控制仍是第二个终端
  （`bash scripts/run_keyboard.sh`）。pytest/harness 因自行管理仿真器，传 `start_sim:=false`。

### 0.2 RL 本体观测 → 固定 50 Hz 推理

- 频率/队列配置（`robot_control.yaml` → `rl_quadruped_controller.ros__parameters`）：
  `update_rate: 500`、`observation_rate_hz: 500.0`、`inference_rate_hz: 50.0`、
  `observation_queue_size: 100`。
- `StateRL::run()`（controller_manager 500 Hz）每拍捕获 `ProprioceptiveFrame`：
  IMU 四元数/角速度/加速度、12 关节 q/dq、控制命令、上一动作（模型 joint_order）。
  `ProprioceptiveObservation::update()` 写入线程安全有界 ring buffer（默认 100 帧；
  写满后覆盖最旧帧，`obs_dropped` 统计的是被覆盖的旧帧数——100 帧×500 Hz 即 0.2 s
  高频率窗口，**不是数据丢失报错**）。
- 另一个 **50 Hz 固定节拍 sampler 线程**（`sleep_until`/条件变量 + 队列互斥锁）锁内取
  最新帧，推入容量 100 的 inference input queue；**50 Hz inference 线程** latest-wins
  消费并执行推理，写回位置/增益命令（`command_mutex_` 保护）；控制器线程每拍写命令。
  `use_rl_thread: false` 保留同步降级路径（仍按 50 Hz 采样/推理）。`observation_rate_hz`
  低于 controller tick 时按该值限频；高于 controller tick 时以 controller tick 为上限并在启动日志警告。
  `bridge_rate_hz` 与 `robot_control.yaml` 的 `controller_manager.update_rate` 不一致时，共享
  bringup 也会在启动日志警告（测试/默认配置要求二者相等）。
- 抽象与文件：
  - `controllers/rl_quadruped_controller/include/rl_quadruped_controller/observation/`：
    `ObservationSource`（纯接口）、`ProprioceptiveObservation`（本体观测）、
    `ObservationQueue<T>`（线程安全有界队列）、`ObservationHistory`（后端无关历史）。
    未来视觉/深度源（例如 10/50 Hz）可实现 `ObservationSource` 并使用自己的
    `ObservationQueue<T>`；推理仍保持 50 Hz，不随源频率变化。
  - `StateRL` 不再包含 Torch 类型；观测/历史/帧拼接/动作后处理对后端无关。
  - 目录规范（RL 重构）：所有 `.h/.hpp` 位于 `include/rl_quadruped_controller/`，
    `src/` 仅 `.cpp`；`RlQuadrupedController.h` 已从 `src/` 移入；CMake 安装头文件到
    标准 `include/rl_quadruped_controller/...`。静态测试断言 `src/` 无头文件。
- 实测（himloco.pt，Torch，进入 RL 后连续 6 s；`rl_pipeline/control.log`）：
  `updates=500.0 Hz, sampled=49.5–50.4 Hz, inference=49.5–50.4 Hz, obs_queue=100/100`，
  推理无错误；进入 RL 的 FSM 序列为 `passive → fixed down → fixed stand → rl`。

### 0.3 推理模块 `rl_inference`（PyTorch / ONNX / MNN）

- [`libraries/rl_inference`](libraries/rl_inference/README.md) 定义：
  `Tensor{name, shape, data}`、`InferenceRequest`、`InferenceResult`、纯虚
  `InferenceBackend`（`name`, `inputNames`, `outputNames`, `load`, `infer`）以及
  `createInferenceBackend(name)` / `availableInferenceBackends()`。
- 三个可切换后端：`torch`（`.pt` TorchScript，libtorch 2.5.0）、`onnx`（`.onnx`，
  ONNX Runtime 1.18.1）、`mnn`（`.mnn`，MNN 3.0.0）；依赖缺失时该后端不编译，
  请求它会在启动时抛出列出可用后端的错误。当前环境三者都编译且可用。
- 在 `robot_control.yaml` 选择：
  ```yaml
  inference_backend: "onnx"    # 默认 onnx；也支持 torch | mnn
  inference_model: ""          # 空 = 用 <model_folder>/config.yaml 的 model_name；可填 .onnx/.mnn 文件
  ```
- **v0.0.5 起默认 `onnx` + `himloco.onnx`**（启动时一次性加载，50 Hz 推理）；不再默认 Torch。
  推理类型按描述包目录分组：`config/onnx/`、`config/pytorch/`、`config/mnn/`；
  `inference_backend` 在初始化时选择目录，运行时不切换。
- `himloco` / `legged_gym` / `robot_lab` 的 `.pt` 已转换为 `config/onnx/<model>/`，原 `.pt`
  在 `config/pytorch/`，`himloco.mnn` 在 `config/mnn/`。ONNX opset 17，输入 `observations`、
  输出 `actions`。Torch vs ONNX 数值等价（同 seed 最大绝对误差：himloco 1.3e-6、
  legged_gym 2.4e-6、robot_lab 7.6e-6）。
- **追加：`himloco.pt` 已转换为 `himloco.onnx` / `himloco.mnn` 并随仓库提供**（转换脚本
  `scripts/tools/convert_rl_policy.py`）。`inference_backend: "onnx"|"mnn"` 且
  `inference_model: ""` 时会自动选同 stem 的 `.onnx`/`.mnn`；三后端对同一输入的
  数值等价（max diff：ONNX 9.7e-7、MNN 2.5e-6 vs Torch），ONNX/MNN 的 RL probe 也已实跑
  （500 Hz updates、≈50 Hz 推理、300 次无错误）。详见
  [docs/validation/v0.0.3/rl_backends/README.md](docs/validation/v0.0.3/rl_backends/README.md)。
  `inference_model` 仍可显式覆盖模型文件。
- 依赖位置（本机）：`~/quadruped_deps/{libtorch,onnxruntime,mnn}`，可选
  `source ~/quadruped_deps/inference_env.sh`；CMake 自动发现（`QUADRUPED_DEPS_ROOT`）。
- 测试：`colcon test --packages-select rl_inference rl_quadruped_controller` —
  `rl_inference` 4 个 gtest 套件（19 cases）与 RL `test_observation_pipeline`（5 cases）
  全部通过。

### 0.4 IMU 发布与 MuJoCo 频率：核查 → 统一为 500 Hz（可配置）

- **v0.0.2 实际不是 500 Hz**：`imu_sensor_broadcaster` 2.54.1 没有 publish_rate 参数，
  它在 controller_manager 每次 `update()` 时发布；v0.0.2 `controller_manager.update_rate`
  是 1000 Hz，且外部 `unitree_mujoco` bridge 的 `RecurrentThread` 硬编码 1000 µs
  （1000 Hz）。高频率采样探针实测 v0.0.2：IMU **1000.2 Hz**、/joint_states **1000.0 Hz**
  （此前 verify 的 24.8/23.8 Hz 是 50 Hz spin 驱动少算，已修正测量方法）。
- **v0.0.3 统一为 500 Hz**：`robot_control.yaml` 的 `controller_manager.update_rate: 500`、
  guide/RL `update_rate: 500`（OCS2 原本 500）；IMU broadcaster 随之为 500 Hz；
  unitree_mujoco 增加 `bridge_rate_hz`（默认 500；external `simulate/config.yaml` 可改，
  也可 `--bridge_rate N` 覆盖），新增
  [`scripts/patches/unitree_mujoco_bridge_rate.patch`](scripts/patches/unitree_mujoco_bridge_rate.patch)
  并由 `scripts/setup_env.sh` 应用。launch 的 `bridge_rate_hz` 默认 500，与 config 的
  controller_manager rate 由静态测试断言相等。
- 实测 v0.0.3：smoke 中 `/joint_states` **505.8 Hz**、IMU **501.3 Hz**（阈值
  500 ± 40）；高频率探针 500.0 Hz。修改时需同时改 `controller_manager.update_rate`
  与 launch `bridge_rate_hz`/external `config.yaml`；`imu_sensor_broadcaster` 本身无独立
  rate 参数（stock 行为）。已知限制：`/joint_states.name` 顺序仍由上游 broadcaster
  `unordered_map` 决定，不保证（v0.0.2 §1.4）。

### 0.5 v0.0.3 验证摘要与边界

- 完整 pytest：**29 passed, 1 warning**（256.25 s，约 4 分 16 秒）；smoke **20 / 20 PASS**（34.7 s，
  IMU 501.3 Hz / joint_states 505.8 Hz；stand qdot 0.016、
  TROTTING qdot 1.161 rad/s、前进 dx +0.370 m / dy +0.025 m）。
- RL pipeline probe（Torch/himloco）：更新 500 Hz、采样/推理 ≈50 Hz、队列 100 帧；
  `rl_inference` gtest 4/4 suites（19 cases）、observation gtest 5/5。
- 本轮**未验证/限制**：
  - OCS2 模块与 launch 入口保留，但**不在当前验证流程中**：本机仍缺依赖、未构建、未实跑；
    当前验证只启动 guide（29 项 pytest/smoke）与 RL（probe）。
  - RL 验证了 Torch/ONNX/MNN + himloco 的数值等价（ONNX/MNN 已转换随仓库提供）与
    观测/推理链路；**未验证策略质量/长时稳定性**，也未验证其它 model_folder 的转换。
  - 视觉/深度观测源尚未实现（只保留 `ObservationSource` + 通用队列抽象）。
  - `obs_queue` 是 500 Hz×100 帧 ring（满后覆盖旧帧）；若未来需要 50 Hz×100 帧（2 s）
    或跨源对齐/融合，需按训练配置重新设计窗口/同步策略。
  - 500 Hz 下 TROTTING 稳定包络仍按 v0.0.2 安全输入测试；不宣称任意输入稳定。
    `RL` 与 guide 的 `update_rate` 已统一 500；v0.0.2 的 CPU A/B 是 1000 Hz 基线，未重跑。
  - 未改的旧序遗留（OCS2 静态 urdf、Gazebo xacro/config）仍在；OCS2/RL/Gazebo/真实 Go2
    的完整验收未做。
  - 单命令 launch 用 **固定 `sim_startup_delay:=3.0` 秒**（无就绪探针），冷启动较慢的机器可
    调大；`start_sim:=false` 时由调用方保证仿真器已就绪。
- 详细证据：[docs/validation/v0.0.3/README.md](docs/validation/v0.0.3/README.md)。

### 0.6 v0.0.4：RL 控制器 FSM 槽位式多策略加载与 `joint_order` 重构

> 分支 `v0.0.4`（基线 `main@44b1ad6`，v0.0.3 已合并）。本轮只改 RL 控制器；OCS2 模块保留，
> 但不在当前验证流程中（不启动 OCS2 controller）。

- **按 FSM 槽位一次性加载策略**：`robot_control.yaml` 新增
  ```yaml
  policy_models:
    rl:
      folder: "himloco"
      # inference_backend: "onnx"   # 可选 per-slot override（torch/onnx/mnn）
      # inference_model: "himloco.onnx"
    # 未来模型驱动状态：stand / down 槽位
  ```
  Controller `on_init` 读取全部槽位，`on_configure` 构造 `RLModelManager` 并**一次性加载
  所有已配置模型**（任一失败则 `on_configure` 返回 ERROR）；`StateRL` 绑定 `rl` 槽。
  **策略切换 = FSM 状态切换**，没有运行时 model_request topic/pending/preload 路径。
  旧 `model_folder` 仍作为 `rl` 槽的兼容 fallback。
  per-slot `inference_backend: "onnx"|"mnn"` 会加载同 stem 转换文件（himloco 三格式已实跑）。
- **模型清单 + 联合顺序适配**：[`PolicyModelConfig`](controllers/rl_quadruped_controller/include/rl_quadruped_controller/model/PolicyModelConfig.h)
  解析每个 `<config>/<folder>/config.yaml`，校验 observation layout/history/数组长度后建立
  `model_to_robot`/`robot_to_model`：
  - `joint_order`（可选，缺省=controller `joints`）描述模型 action 与 dof_pos/dof_vel/actions
    观测的联合顺序；所有 per-joint 数组（clip、hip indices、rl_kp/kd、default_dof_pos 等）
    按模型顺序书写；输出映射回机器人顺序生成 position/kp/kd 目标，观测反向映射；
  - 支持模型 `inference_backend`/`inference_model`、`input_name`/`output_name`、可选
    `default_dof_pos`（缺省用 `stand_pos` 按 `joint_order` 映射）；
  - himloco / legged_gym 的 `joint_order` 为 FL, FR, RL, RR；**robot_lab 为 FR, FL, RR, RL**
    （旧 gazebo.yaml RL 的 joints 顺序）并补 `default_dof_pos` hips=0.0。
- **模型驱动的 FixedStand（翻身站立默认）与 FixedDown（可选）**：新增通用 `PolicyState`
  （[`PolicyState.h`](controllers/rl_quadruped_controller/include/rl_quadruped_controller/FSM/PolicyState.h)），
  从 `PolicyTransition.h` 取 `RL`/`STAND`/`DOWN` 的 command→FSM 映射。**v0.0.5 默认
  `stand=stand_up`**：用户训练的 IsaacLab Go2-GetUp-Mixed 翻身站立策略（`go2_getup_final.pt`
  iter 1800）导出为 `config/{onnx,pytorch}/stand_up/policy.{onnx,pt}` + `config.yaml`；
  `rl` 仍为 himloco；`down` 未配置，FixedDown 仍是旧 PD。`stand_up` 的 42 维×5 历史采用
  **term-major 布局**，训练侧关节顺序为**按关节类型分组**（4 hip → 4 thigh → 4 calf），
  与控制器 FL, FR, RL, RR 的按腿顺序通过 `joint_order`/`controller_joint_order` 做 name-based
  remap；动作 scale=0.5、EMA α=0.6（首次从当前关节位置起滤）。STAND 停留约 1.8 s 且直立
  （gravity z ≤ −0.90）+ 关节接近默认姿态（mean |q−q_default| ≤ 0.35）持续 0.3 s 后**自动进入
  RL（himloco）**；command 1/2/3 仍可覆盖。**只验证了从趴下姿态翻身站立→自动切 himloco**；
  没有底座高度/足端接触观测，未验证任意倾倒姿态/楼梯/真机。
- **`RLModelManager`**（[`RLModelManager.h`](controllers/rl_quadruped_controller/include/rl_quadruped_controller/model/RLModelManager.h)）：
  构造时 eager load `policy_models` 全部槽位；提供 `availableModels()`、`slots()`、
  `loadedModels()`、`hasSlot(slot)`、`modelForSlot(slot)`；每个槽位持有独立
  `LoadedPolicyModel`/`InferenceBackend`，通过 `CtrlComponent` 共享给各 FSM 状态。
  没有 pending/热切换/卸载 API。
- **删除 Estimator/KDL 旧估计栈**：`Estimator.{h,cpp}`、`QuadrupedRobot`/`RobotLeg`、
  `LowPassFilter` 及 `CtrlComponent` 估计器字段、robot_description 订阅、foot_force RL 参数全部移除。
  RL 不再解析 URDF/质量/惯量/KDL；不再提供 `lin_vel` 观测（清单明确拒绝），也不再有
  Estimator `safety()` 回退。旧 FixedDown/FixedStand 仍为 PD 实现，未来可由模型槽替代。
- 验证：9 包构建通过（无 warning）；完整 pytest **29 passed**（244.71 s）；静态 17 passed；
  `test_model_manager` 7 cases、`test_policy_state` 3 cases（command/FSM 映射）、observation
  6 cases、`rl_inference` 20 cases（共 7 gtest 套件/36 cases）通过；默认 RL probe 为
  `rl=himloco, stand=stand_up`：加载 `config/onnx/stand_up/policy.onnx` → fixed down（PD）→
  fixed stand（stand_up）→ 自动 RL（himloco），500 Hz updates / ≈50 Hz inference / 300 次推理；
  getup TorchScript vs ONNX max diff 4.8e-7；ONNX 默认、pytorch/mnn 类型选择均实跑。
- 未验收/限制：`down` 仍为旧 PD（无趴下策略）；getup 仅验证从趴下姿态起身（未验证任意倾倒/
  楼梯/真机/慢速平稳性）；没有底座高度/足端接触门限；策略质量/长时稳定性；`lin_vel` 无来源；
  `joint_order` 同时用于 action 与 dof 观测；无运行时 unload/reload；其它模型 ONNX/MNN 转换未验证。
  详见 [`controllers/rl_quadruped_controller/README.md`](controllers/rl_quadruped_controller/README.md)。

### 0.7 v0.0.5（历史设计，已合并到 main@5513e48）：AS2-W 描述 / 动态策略槽位 / ONNX 默认

> 以下为 v0.0.5 的历史记录（当时的 4 状态 FSM 含 `FIXEDSTAND`）。**v0.0.6 已删除 RL 控制器的
> FIXEDSTAND、StateFixedStand 与 command 3 路径**；当前状态机、StandUp Action、摔倒恢复与
> rqt 行为以 §0.8 与
> [docs/state_machine/README.md](docs/state_machine/README.md) 为准。

- **AS2-W 官方描述**：导入官方 `unitree_ros` `robots/as2w_description`（URDF + 18 STL，
  BSD-3-Clause）到 [`descriptions/unitree/as2w_description/`](descriptions/unitree/as2w_description/README.md)；
  16 驱动关节 = 12 腿 + 4 轮。官方无 AS2-W 的 MuJoCo MJCF / SDK 示例，集成缺口见 todo.md。
- **训练结果放描述包，按推理类型分目录**：
  `<robot_pkg>/config/{onnx,pytorch,mnn}/<model_folder>/config.yaml + weights`；
  `robot_control.yaml` 的 `inference_backend`（默认 `onnx`；可 per-slot 覆盖为
  `pytorch`/`torch`/`mnn`）选择加载哪个类型目录，**仅初始化时生效**；`policy_models.<slot>.folder`
  指定模型 folder。`on_init` 动态发现所有 `policy_models.<slot>.*`，启动时统一 eager-load。
- **ONNX 作为默认推理后端**：`robot_control.yaml` `inference_backend: "onnx"`（代码默认值
  同步改为 onnx）；当前 `himloco`/`legged_gym`/`robot_lab`/`stand_up` 的 `.onnx` 在
  `config/onnx/<model>/`，`.pt` 在 `config/pytorch/<model>/`（opset 17，输入
  `observations` → 输出 `actions`）；启动时加载 `config/onnx/`。默认 RL probe 实测
  `backend=onnx`、500 Hz updates、≈50 Hz inference、300 次推理通过；改为 `pytorch`/`mnn`
  的全局选择也已实跑。
- **go2 翻身站立模型部署（stand_up）**：导入用户训练并导出的 `go2_getup_final.pt`（iter 1800）
  → `config/{onnx,pytorch}/stand_up/{policy.onnx,policy.pt,config.yaml}`；`stand` 槽改为
  `stand_up`，`rl` 仍为 himloco。实现 term-major 5 步历史（42×5=210）、训练侧按关节类型
  分组顺序到控制器按腿顺序的 name-based remap、`action_ema_alpha=0.6` 及首次从当前关节
  位置初始化；该盲策略无 commands / lin_vel 观测。STAND 停留 1.8 s + 直立
  （g_z≤−0.90）+ 默认姿态附近（mean joint error≤0.35）持续 0.3 s → 自动进入 RL（himloco）；
  实测固定 down→fixed stand→自动 RL 全流程（getup 阶段 500/50 Hz、300 次推理）。
- **摔倒检测 → 阻尼 → stand_up 自动恢复**：RL 中 IMU projected gravity z > −0.5 连续 0.4 s
  → 退出 RL 进入 PASSIVE 阻尼 0.6 s → FIXEDSTAND（stand_up 模型）→ 直立后自动切回 RL
  （himloco）；参数在 `robot_control.yaml` 的 `fall_recovery.*`，command 1/2 可覆盖。
  强制触发状态机测试（阈值 −1.5）验证了 `RL→PASSIVE→FIXEDSTAND→RL` 全环；未做真实物理摔倒
  验证，且仅用姿态+持续时间检测（无高度/足端接触）。
- **无手柄 rqt 控制页**：新增 `commands/rqt_rl_fsm_control`（ament_python，rqt_gui_py，
  plugin.xml）+ `scripts/run_rqt_control.sh`；控制器新增 `/rl_quadruped_controller/fsm_state`
  （std_msgs/String，切换+5Hz，transient_local）反馈。页面按钮/状态驱动宏实现一键
  PASSIVE→FIXEDDOWN→stand_up→RL，另有阻尼/趴下/进入 RL/速度；MuJoCo 实机点击「一键翻身站立」
  后日志 passive→down→stand→rl 全链路通过（截图见 `docs/validation/v0.0.5/rqt_rl_fsm_control.png`）。
  build.sh 现构建 10 包。
- 待办：AS2-W 16-DOF 轮足接口、MuJoCo 模型、AS2 `unitree_hg` 硬件接口、多技能 FSM、
  down/慢速平稳/任意倾倒与真机验收（详见 todo.md）。

### 0.8 v0.0.6（当前）：3 状态 FSM + StandUp Action（无 FIXEDSTAND）

- **FSM 只保留 3 个状态：`PASSIVE` / `FIXEDDOWN` / `RL`**。RL 控制器不再有 `FIXEDSTAND`：
  `StateFixedStand.{h,cpp}` 已删除；`FSMStateName::FIXEDSTAND` 仅留给独立旧 guide 控制器；
  RL 的 `PolicyTransition::STAND`、command 3→RL 路径已删除；`FIXEDDOWN` 的 `command 2`
  不再触发站立（dwell 后只认 `command 1 → PASSIVE`）。
- **RL 是复合状态**：`StateRL` 内部两个 phase（不是 FSM 状态）——
  `stand_up`（policy slot `stand` = stand_up ONNX）→ 稳定后自动切 `locomotion`
  （policy slot `rl` = 主运动模型；当前 himloco，以后换 `policy_models.rl.folder` 即换模型，
  FSM 不变）。phase 通过 `/rl_quadruped_controller/rl_phase`（`stand_up` / `locomotion`）发布；
  `fsm_state` 始终只有 `passive` / `fixed down` / `rl`。
- **新增 StandUp Action**：`control_input_msgs/action/StandUp`，action
  `/rl_quadruped_controller/stand_up`（空 Goal；feedback：phase/fsm_state/elapsed/gz/qerr；
  result success/message；支持 cancel）。入口路线：
  - `FIXEDDOWN` → 等 1.8 s dwell → `RL stand_up`；
  - `PASSIVE`（无 fall pending）→ 先 `FIXEDDOWN`（安全趴下）→ dwell → `RL stand_up`；
  - `PASSIVE`（fall pending）→ 接续阻尼到 0.6 s → `RL stand_up`；
  - `RL locomotion` → 先 `PASSIVE` 阻尼 0.6 s → `RL stand_up`；
  - `RL stand_up` → reject/abort；cancel → 回 PASSIVE；command 1/2 可 abort/覆盖；
  - action success 仅当 stand_up 稳定并自动切到 locomotion（主模型）。
- **自动摔倒恢复**：`RL locomotion` 中 `projected gz > −0.5` 连续 0.4 s → `PASSIVE` 阻尼
  0.6 s → `RL stand_up` → 稳定后自动 `RL locomotion`；**没有 FIXEDSTAND**，与 StandUp Action
  共用 stand_up→locomotion 段。`stand_up` 最短 phase 1.8 s + gate 0.3 s（`gz ≤ −0.90`、
  `mean|q−q0| ≤ 0.35`）；没有失败超时/重试。
- **rqt 页面改为 Action 版**：`调用站立 StandUp Action` + `阻尼`/`趴下`/`停止/取消` +
  `RL locomotion` 速度；订阅 `fsm_state` 与 `rl_phase`；没有旧“一键 macro”/“进入 RL”按钮。
  MuJoCo 实机从 PASSIVE 点击 Action 按钮 → `PASSIVE→FIXEDDOWN→RL stand_up→RL locomotion`
  （action success）；从 `FIXEDDOWN` / `RL locomotion` 的 Action 与 cancel、强制摔倒恢复
  测试均通过。详见 [docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)。
- **状态机文档与 Excalidraw 图已重绘**：3 状态总览、StandUp Action 按状态路径流程图、
  rqt/Action 时序图（`.excalidraw` 可编辑 + PNG），见
  [docs/state_machine/README.md](docs/state_machine/README.md) 与
  [diagrams/](docs/state_machine/diagrams/)。
- 验证：Build 10 packages；colcon 44 tests；gtest 37 cases（policy_state 4）；静态 17；
  默认 probe（`rl=himloco, stand=stand_up`, ONNX）：`passive → fixed down → rl stand_up →
  rl locomotion`，500/50 Hz、300 次推理；stand_up→locomotion 实测 1.80 s；Action from PASSIVE
  约 3.7 s、from RL locomotion 先 0.6 s damping。完整记录见
  [docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)。
- **随机摔倒站立演示（v0.0.6 追加）**：随机生成 3 个摔倒姿态（随机 roll/pitch/yaw、位置/
  高度、12 关节角，种子 `20261227 + 101·i`），在 `RL locomotion` 下经 keyframe 载入并调用
  同一个 StandUp Action；3/3 成功，每次 2.41 s，默认门限未放宽，成功后 2.2 s 无复倒。
  视频/GIF/分镜：[docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)；
  新增 `scripts/tools/gen_fallen_pose_scene.py`、`scripts/tools/random_pose_standup_demo.py`、
  `scripts/run_random_pose_demo.sh`。另 8 个 near-down/default-tilt 随机样本也在 MuJoCo 中
  恢复成功；仍是仿真 keyframe 注入，非真实推倒/任意姿态/真机验收。
- 待办：见 [todo.md](todo.md)（Action 超时/重试、真实摔倒/楼梯/高台、`stand` 槽兼容、rqt 细节、
  AS2-W/多技能 FSM）。

## 1. v0.0.2 做了什么

| 项目 | v0.0.1 | v0.0.2 |
|---|---|---|
| MuJoCo C++ SDK | 3.3.3 → `/opt/mujoco` | **4.2.0**，Conan 包 `mujoco/4.2.0` |
| unitree_sdk2 / CycloneDDS | 手装到 `/opt/unitree_robotics` | **Conan 2.36.0** 包 `unitree_sdk2/2.0.0+be1afa8`（含 bundled CycloneDDS 0.10.2） |
| 外部 native 依赖安装方式 | `/opt` + 全局 ldconfig | **Conan 2 默认路径**（用户 cache，不写 `/opt`、不跑 ldconfig）；ROS2/apt/colcon 不变 |
| unitree_mujoco 补丁 | 3.3.3 补丁 + 手写 CMake shim | **4.2.0 补丁**；4.2.0 官方 tar 自带 CMake config，不需要 shim |
| 自动验收 | `verify_mujoco_sim.sh` 20 项 | 保持 20 项并更新到 4.2.0 + Conan；**新增 pytest 29 项** |
| controller_manager executor | `ros2_control_node` 默认 `MultiThreadedExecutor` | 仓库自建 `quadruped_control_node` 默认 **`SingleThreadedExecutor`**；`control_executor:=multi` 回退 |
| CPU 观测 | 无逐秒统计 | 1 s CPU monitor + single/multi A/B（3 trials/arm）；**CPU 基本持平，线程数 45→22** |
| 默认关节/腿顺序 | guide: FR, FL, RR, RL；xacro 同为 FR 序 | **FL, FR, RL, RR**（xacro / ros2_control / guide 参数 / 控制器内部）；硬件按名称映射 SDK 线序 |
| 控制器 | — | TROTTING 进入/重新起步重置步态相位与 yaw 滤波；WaveGenerator 成员初始化修复 |
| 测试覆盖 | 站立、前进、键盘 | + FREE STAND、SWING TEST、BALANCE TEST、后退、左右侧移、左右转向、真实 PTY 键盘 |
| 文档 | `docs/validation/v0.0.1/` | + `docs/validation/v0.0.2/`、`tests/README.md`、`conan/README.md` |

### 1.1 MuJoCo 4.2.0 升级要点

- 新增 [`scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`](scripts/patches/unitree_mujoco_mujoco_4.2.0.patch)：
  适配 4.2.0 移除的 `MJDATA_POINTERS_PREAMBLE` / `mjOption::apirate` / 旧
  `mjv_moveCamera` 参数 / `mjWARN_VGEOMFULL`，并将 Island 检查改为 4.2.0 的
  `!mjDISABLED(mjDSBL_ISLAND)`（3.3.3 的 `mjENBL_ISLAND` 已不存在）。
- 固定 `unitree_mujoco@ace9423` 在 4.2.0 下 `loadXML` 无警告；Go2 模型统计量
  （nq=19、nv=18、nu=12、nbody=18、ngeom=57、njnt=13、nsensor=45、nsensordata=56、
  nkey=1）与 3.3.3 一致；零控制 6 s 被动跌落轨迹一致到 `1e-6`，足端接触力差 ≤0.003 N。
- 唯一观察到的默认差异：`mjOption::ccd_iterations` 3.3.3=50 → 4.2.0=35；本次未观察
  到 Go2 行为影响，未强制改回 50（见 [todo.md](todo.md)）。
- 4.2.0 的 unitree_mujoco GUI 在 WSLg 下实测窗口可见、`lowstate` 探针约 889 Hz；
  E2E 经 PASSIVE → FIXEDSTAND → TROTTING → FIXEDSTAND 已与 Conan/4.2.0 控制栈跑通。
- 旧 3.3.3 补丁与手写 `mujoco-3.3.3-cmake/` 已从 v0.0.2 删除（历史保留在 `v0.0.1` 分支）。

### 1.2 Conan 2 的结论（TL;DR）

**可行，并且 v0.0.2 默认采用**，但边界是“**外部 native 依赖打包 + 工具链 + 运行环境**”：

- ✅ Conan 管理：`mujoco/4.2.0`（官方 4.2.0 Linux x86_64 二进制 tar 重打包，含 headers、
  `libmujoco.so.4.2.0`、上游 CMake config）与 `unitree_sdk2/2.0.0+be1afa8`（固定
  commit archive，含 `libunitree_sdk2.a` 与 bundled `libddsc.so.0`/`libddscxx.so.0`）。
- ✅ 默认流程：`scripts/setup_env.sh` → `scripts/conan_install.sh`（生成
  `build/conan/*`）→ `scripts/build.sh`（colcon + Conan toolchain）→
  `source scripts/env.sh`（自动 source `conanrun.sh`，并移除旧 `/opt` 路径）→ 运行。
- ✅ 运行时 `ldd`/CMakeCache 指向 `~/.conan2/p/b/...`；没有写 `/opt`，没有运行
  `ldconfig`。旧 `/opt`、`/usr/local` 文件保留但不再由 v0.0.2 流程使用。
- ⚠️ 不管理：ROS2 / ros2_control / pluginlib / ament / colcon、Boost/glfw/yaml-cpp/fmt/
  X11 等系统库；`unitree_mujoco` 源码与 patch 仍是外部 pinned 源码树（不是 Conan 包）。
- ⚠️ 仅 Linux x86_64；无干净机器 CI；apt 版本未锁定；详见
  [`conan/README.md`](conan/README.md) 与 [todo.md](todo.md)。

### 1.3 SingleThreadedExecutor 与 CPU 实测（追加）

- v0.0.2 默认把 `controller_manager` 的 ROS 回调 executor 从官方
  `ros2_control_node` 的 `MultiThreadedExecutor` 换为仓库自建
  `quadruped_control_node` 的 **`SingleThreadedExecutor`**；1000 Hz
  controller_manager 更新线程逻辑与官方 2.54.4 一致。可用
  `bash scripts/run_control.sh control_executor:=multi` 或
  `CONTROL_EXECUTOR=multi` 回退多线程。
- 同一二进制、3 trials ×（8 s FIXEDSTAND + 8 s TROTTING 前进）、1 s 采样：
  相对 multi，single 的明确收益是 controller 进程线程数 **45 → 22**；
  **CPU 没有大幅下降**：FIXEDSTAND 时 controller **35.38% vs 34.83%**、
  整栈 **76.96% vs 75.43%**；TROTTING 时 controller **39.76% vs 39.67%**、
  整栈 **80.68% vs 80.83%**（占单核，n=24，差异在 ±1–2 pp 噪声内）。
  主要 CPU 在 1000 Hz 更新线程、`unitree_mujoco`（约 32% 单核）和
  `robot_state_publisher`（约 8% 单核），不随 executor 改变。
- 1 s 采样日志与统计：[`docs/validation/v0.0.2/executor_cpu/`](docs/validation/v0.0.2/executor_cpu/)；
  方法、逐 trial/线程数/解释见
  [`executor_cpu_comparison.md`](docs/validation/v0.0.2/executor_cpu_comparison.md)。
  复跑：`bash scripts/run_executor_cpu_benchmark.sh --runs 3`；对运行中的栈也可用
  `python3 scripts/cpu_monitor.py --duration 30` 输出同样的 1 行/秒统计。

### 1.4 默认关节顺序 FL, FR, RL, RR（追加）

- 用户默认偏好统一为 **FL, FR, RL, RR**（front-left, front-right, rear-left,
  rear-right），替代原 guide 路径的 `FR, FL, RR, RL`。改动覆盖已验证的 Go2 路径：
  - `xacro/robot.xacro` 的 leg include 顺序、`xacro/ros2_control.xacro` 的 12 个
    `<joint>` 块与 `foot_force` 传感器接口顺序；
  - `robot_control.yaml` 中 `unitree_guide_controller` 的 `joints`、`down_pos`
    数值、`feet_names`（RL 的 `joints` 原本已是 FL, FR, RL, RR；OCS2 的静态
    URDF/配置未统一，未验收、未改）；
  - 控制器内部：`QuadrupedRobot` 的链/腿顺序、`StateSwingTest` 的 FR 腿（现为
    index 1，低增益/力矩槽 3..5）、`StateFreeStand` 的 FR 锚点、`StateTrotting`
    的 FR 脚高索引、`Estimator` 的 28×28 `RInit_` 协方差腿块（按块置换，
    保持原调参）、`WaveGenerator` bias 重排为 `(0.5, 0, 0, 0.5)`（保持原物理
    FR+RL 对角先迈）；
  - `HardwareUnitree` 按 **joint/sensor 名称** 映射 Unitree SDK 线序
    `FR(0..2), FL(3..5), RR(6..8), RL(9..11)` 与 `foot_force [FR,FL,RR,RL]`；
    `read()/write()` 内部数组仍是 SDK 线序，导出接口按新默认顺序；
  - 测试 `JOINT_ORDER`/`FEET`/`foot_force` 预期更新；`test_01` 断言 controller
    日志中的 `Joint state interface order` / `Joint command interface order` 严格
    为 FL, FR, RL, RR；`test_02/04/...` 按名称验证姿态与腿行为。
- **`/joint_states.name` 顺序注意**：ROS2 Humble 的官方 `joint_state_broadcaster`
  2.54.1 用 `std::unordered_map` 构建 `joint_names_`，因此 **该话题里的 name 数组
  顺序不保证**（值按 name 对应正确）；这不是本仓库可配置的。若需要 `/joint_states`
  也严格有序，需替换 broadcaster 或增加排序转发层（未在本次加入）。controller
  实际收到的 state/command 接口顺序已被日志和 pytest 验证为 FL, FR, RL, RR。
- 验证：完整 29 项 pytest、20 项 smoke 均在新顺序下通过（[validation](docs/validation/v0.0.2/README.md)、
  `pytest.log`）。
- **未改的旧序遗留**：`descriptions/unitree/go2_description/urdf/robot.urdf`
  （OCS2 的旧静态 URDF）、`xacro/gazebo.xacro`、`config/gazebo.yaml` 等未验收
  路线仍可能保留旧顺序；OCS2/RL/Gazebo 未适配、未验收，详见 `todo.md` §6/§7。

## 2. 能力与边界

| 能力 | 状态 |
|---|---|
| WSL2 Ubuntu 22.04 + ROS2 Humble 环境适配 | ✅ 已验证 |
| `unitree_mujoco` Go2 场景（MuJoCo **4.2.0**，WSLg 窗口） | ✅ 已验证 |
| `hardware_unitree_sdk2` + `ros2_control`（controller_manager 1000 Hz，FSM 控制器 200 Hz） | ✅ 已验证 |
| FSM：PASSIVE / FIXEDDOWN / FIXEDSTAND / FREE STAND / SWING TEST / BALANCE TEST / TROTTING | ✅ 功能回归已覆盖（中等输入/短时） |
| TROTTING 前进 / 后退 / 左右侧移 / 左右转向 | ✅ 回归通过（安全输入包络，见 §5.3） |
| 默认关节/腿顺序 | FL, FR, RL, RR（xacro、ros2_control、guide 参数、foot_force、控制器内部一致；硬件按名称映射 SDK 线序） |
| `keyboard_input` 真实键盘节点（PTY 自动化） | ✅ 已验证 |
| RViz2 默认启动 + `use_rviz:=false` 无头 | ✅ 已验证（无头流程在 pytest 中） |
| 一键环境安装 / 构建 / 运行 / 验证 / 测试脚本 | ✅ 已提供 |
| Conan 2 外部 native 依赖管理（默认） | ✅ 已验证；边界见 §1.2 |
| TROTTING 大步/长时输入、跌倒恢复、长时间耐久 | ⚠️ 未稳定/未验收（见 todo.md §1） |
| OCS2、RL、Gazebo、真实 Go2、其他机型 | ⚠️ 未在本次适配/验收 |

## 3. 环境与架构

### 3.1 已验证的环境

| 项 | 版本 / 说明 |
|---|---|
| 系统 | Windows 11 + WSL2，Ubuntu 22.04.5 LTS（内核 `6.6.87.2-microsoft-standard-WSL2`） |
| ROS2 | Humble，`/opt/ros/humble`（原生安装，`ros-humble-desktop`） |
| ros2_control | `controller_manager` 2.54.4，`controller_interface` / `hardware_interface` 2.52.0 |
| controller_manager executor | 仓库自建 `quadruped_control_node`（controller_manager 2.54.4 runner），默认 `SingleThreadedExecutor`；`control_executor:=multi` 回退 |
| 默认关节/腿顺序 | **FL, FR, RL, RR**；Unitree SDK 线序 FR, FL, RR, RL 由 `HardwareUnitree` 按名称映射 |
| 广播器 | `joint_state_broadcaster` 2.54.1，`imu_sensor_broadcaster` 2.54.1 |
| 其他 | `xacro` 2.1.1，`rviz2` 11.2.30，GCC 11.4，CMake 3.22.1，Python 3.10.12，pytest 6.2.5 |
| MuJoCo C++ SDK | **4.2.0** ← Conan `mujoco/4.2.0#5e62413f…`（官方 4.2.0 Linux x86_64 tar，sha256 `dcee29be…`） |
| unitree_sdk2 | `be1afa825809fab7b0f1ebd42db6c25a6e080cdb` ← Conan `unitree_sdk2/2.0.0+be1afa8#61277281…`（含 bundled CycloneDDS 0.10.2） |
| Conan | **2.36.0**，venv `~/.local/venvs/conan`，cache `~/.conan2`（可用 `QUADRUPED_CONAN_VENV` 等覆盖） |
| unitree_mujoco | `ace942311ffef188d6ce15fc6728a1aafceeba63` → `~/quadruped_deps/unitree_mujoco`（源码 + 本仓库 patch） |
| ROS2 RMW | `rmw_fastrtps_cpp`（FastDDS，`scripts/env.sh` 默认设置） |
| Unitree DDS | unitree_sdk2 自带 CycloneDDS；仿真用 `interface=lo`，`domain_id=1` |
| 显示 | WSLg（`DISPLAY=:0`）；本机 OpenGL 4.1（WSLg D3D12 / Intel UHD 770） |

> 上游默认分支面向 ROS2 Jazzy；**本分支为 Humble 回移**，不要在同一工作区混用 Jazzy。
> `scripts/setup_env.sh` 的 apt 依赖以 Ubuntu 22.04 为准。

### 3.2 数据流与两套 DDS

```text
终端 A：unitree_mujoco (MuJoCo 4.2.0 [Conan] + unitree_sdk2 [Conan] 的 Go2Bridge)
    │  CycloneDDS：lo，domain_id=1
    │  rt/lowstate ↑        rt/lowcmd ↓         rt/sportmodestate ↑
    ▼
终端 B：quadruped_control_node (ros2_control / FastDDS，默认 single executor)
    ├─ hardware_unitree_sdk2 : HardwareUnitree (SystemInterface 插件)
    ├─ unitree_guide_controller
    ├─ joint_state_broadcaster → /joint_states
    ├─ imu_sensor_broadcaster  → /imu_sensor_broadcaster/imu
    ├─ robot_state_publisher   → /robot_description, /tf
    └─ rviz2（可选，use_rviz:=true）
终端 C：keyboard_input ── /control_input (control_input_msgs/Inputs) ──▶ unitree_guide_controller
```

- **Unitree 侧**：`unitree_mujoco` 的 `Go2Bridge` 与 `hardware_unitree_sdk2` 通过
  `rt/lowstate`、`rt/lowcmd`、`rt/sportmodestate` 通信，使用 **CycloneDDS**，
  `interface=lo`、`domain_id=1`。`simulate/config.yaml` 与
  `go2_description/xacro/ros2_control.xacro` 默认值必须一致。
- **ROS2 侧**：控制器进程同时链接 unitree_sdk2 的 CycloneDDS 与 ROS2 的 FastDDS，
  因此固定 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`。**不要**改用
  `rmw_cyclonedds_cpp`（会与 unitree_sdk2 自带的 CycloneDDS 冲突/重复）。
- ROS2 domain 与 Unitree DDS domain 1 无关：手工运行默认 ROS domain 0；
  `verify_mujoco_sim.sh` 用 **42**；`run_tests.sh` 用 **43**（均可用环境变量覆盖）。

### 3.3 Conan 边界（详细版见 conan/README.md）

- `scripts/conan_install.sh` 创建私有 Conan venv、`conan create` 两个本地 recipe、
  校验 `conan/conan.lock`、执行 `conan install conan --output-folder=build/conan`，
  生成 `conan_toolchain.cmake`、CMakeDeps config（`mujoco-config.cmake`、
  `unitree_sdk2-config.cmake`）和 `conanrun.sh`。
- `scripts/setup_env.sh` 用该 toolchain 构建 `unitree_mujoco`；
  `scripts/build.sh` 用该 toolchain 构建 9 个 ROS2 包（含 v0.0.3 的 bringup / RL / inference）。
- `scripts/env.sh` 自动激活 ROS2 + workspace + FastDDS，并 source
  `build/conan/conanrun.sh`、从 `LD_LIBRARY_PATH` 移除旧 `/opt/unitree_robotics/lib`
  与 `/opt/mujoco/lib`。只需 `source scripts/env.sh`；不需要再 source `conan_env.sh`
  （后者保留为独立/备用 helper）。
- 不使用 ConanCenter（4.2.0 未上架）；两个 recipe 都没有远程依赖；`--no-remote`
  下从 GitHub 官方 tar/archive 下载并做 sha256 校验。离线可用
  `QUADRUPED_CONAN_MUJOCO_TARBALL` / `QUADRUPED_CONAN_UNITREE_SDK2_TARBALL` 指定本地 tar。
- 修改 recipe 后需 `CONAN_RELOCK=1 bash scripts/conan_install.sh`；清理
  `~/.conan2` 或改 `CONAN_HOME` 后需重跑 `conan_install.sh` 并重新构建（生成文件含
  绝对 cache 路径）。

## 4. Quick Start（WSL2 + ROS2 Humble）

### 4.1 前置条件

- Windows 11 的 **WSL2 + WSLg**（或可用 X server）；需要能打开 MuJoCo 窗口。
- Ubuntu 22.04 WSL，**已安装 ROS2 Humble**（`/opt/ros/humble/setup.bash` 存在；
  推荐 `ros-humble-desktop`）。`setup_env.sh` 不负责首次安装 ROS2 本身。
- 普通用户可 `sudo`（仅用于 apt 安装），网络可访问 GitHub / ROS apt 源。
- 本仓库放在 `~/quadruped_ros2_control`（其它路径也可，脚本按自身位置定位仓库）。

```bash
cd ~/quadruped_ros2_control
git checkout v0.0.3
```

### 4.2 安装（全新 v0.0.3）

```bash
bash scripts/setup_env.sh
bash scripts/build.sh
```

`setup_env.sh` 可重复运行，主要步骤：

1. apt 安装/补齐 ROS2 Humble 包、C++ 构建依赖与 `python3-venv`/`python3-pytest`。
2. 克隆并固定 `unitree_sdk2@be1afa8`、`unitree_mujoco@ace9423` 到
   `~/quadruped_deps/`（可用 `QUADRUPED_DEPS_ROOT` 覆盖）。
3. 应用 [`scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`](scripts/patches/unitree_mujoco_mujoco_4.2.0.patch)
   （自动把旧的 3.3.3 patch 还原后再打 4.2.0 patch）以及 v0.0.3 的
   [`scripts/patches/unitree_mujoco_bridge_rate.patch`](scripts/patches/unitree_mujoco_bridge_rate.patch)
   （LowState/IMU bridge 可配置 `bridge_rate_hz`）。
4. 调用 `scripts/conan_install.sh`：建 venv、`conan create` 两个包、按 lock 生成
   `build/conan/`（**不写 `/opt`、不跑 ldconfig**）。
5. 用 Conan toolchain 构建 `unitree_mujoco`（`~/quadruped_deps/unitree_mujoco/simulate/build/unitree_mujoco`），
   并用 `ldd` 检查 `libmujoco.so.4.2.0` 来自 Conan。
6. 写入 `simulate/config.yaml` 的 Go2 默认配置（`lo`、`domain_id=1`、无手柄、
   `bridge_rate_hz: 500`）。

`build.sh` 通过 `build/conan/conan_toolchain.cmake` 构建 10 个包：
`control_input_msgs`、`go2_description`、`hardware_unitree_sdk2`、`keyboard_input`、
`controller_common`、`unitree_guide_controller`、`quadruped_bringup`、`rl_inference`、
`rl_quadruped_controller`、`rqt_rl_fsm_control`。

> RL 推理可选依赖（libtorch / ONNX Runtime / MNN）不在 `setup_env.sh` 自动安装范围内；
> 缺失时 `rl_inference` 仍可构建但对应后端不可用（默认 `onnx` 需要 ONNX Runtime；若改回
> `torch` 则需要 libtorch）。
> 本机路径与版本见 `libraries/rl_inference/README.md` / `docs/validation/v0.0.3/README.md`。

> **从 v0.0.1 升级**：旧 build cache 不能用新 toolchain，且旧 `/opt` 安装不会被使用。
> 请先 `rm -rf build install log`，再 `bash scripts/setup_env.sh && bash scripts/build.sh`。
> `scripts/build.sh` 检测到非 Conan toolchain 的旧 cache 会报错并提示这一流程。
> 旧 `/opt`、`/usr/local` 文件保留无妨；`env.sh` 会移除 `/opt` 的 `LD_LIBRARY_PATH`
> 并使 Conan 优先。想彻底清理可手工删除旧文件（见 todo.md）。

### 4.3 启动仿真 + 控制栈（v0.0.3 单命令）

v0.0.3 起不需要先开两个终端分别启动仿真器和控制栈；在一个已 `source scripts/env.sh`
的终端中：

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description
```

- 默认同时启动外部 `unitree_mujoco`、`robot_state_publisher`、controller_manager、
  broadcasters、`unitree_guide_controller` 与 RViz；仿真器先起，约 3 s 后起控制栈。
- 已有仿真器时加 `start_sim:=false`；不需要 RViz 时加 `use_rviz:=false`；多线程
  executor 用 `control_executor:=multi`（guide 默认 single）。
- RL：`ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description`
  （默认 ONNX/himloco）；OCS2：`ros2 launch ocs2_quadruped_controller mujoco.launch.py ...`
  （OCS2 依赖本轮未安装/未实跑）。
- **RL 无手柄操作**：另开终端 `bash scripts/run_rqt_control.sh`（或先 `ros2 run rqt_gui rqt_gui`，
  再从 Plugins → Robot Control → RL FSM Control 添加）。绿色「调用站立 StandUp Action」
  发送 Action `/rl_quadruped_controller/stand_up`；controller 在 RL 内先跑 stand_up，稳定后
  自动切主运动模型（himloco），顶部状态条同时显示 `fsm_state` 与 `rl_phase`。
  没有 FIXEDSTAND / “进入 RL”按钮；旧 `2→2→3` 流程作废（guide 键盘流程不受影响，见 §4.3.1）。
  RL locomotion 内用 ly/lx/rx 发速度（「停止移动」清零）。详见
  [`commands/rqt_rl_fsm_control/README.md`](commands/rqt_rl_fsm_control/README.md) 与
  [docs/state_machine/README.md](docs/state_machine/README.md)。
- 等控制器 active 后，另开**第二个终端**做键盘控制（仅 guide 需要）：

  ```bash
  cd ~/quadruped_ros2_control
  bash scripts/run_keyboard.sh
  ```

  按键流程：`2` → 等约 2–3 秒 → `2` → `4` → 连按 `W` 加速；空格清零；`2` 回
  FIXEDSTAND；`1` 回 PASSIVE（详见下方 §4.3.1）。RL 用 `/control_input` 的
  command=2→2→3 进入（见 `docs/validation/v0.0.3/README.md` 的 probe；该流程是 v0.0.3–v0.0.5 的
  旧 RL 设计，v0.0.6 起 RL 改用 StandUp Action，见 docs/state_machine/README.md）。
- 兼容旧流程：`bash scripts/run_control.sh` 现在也自动起仿真器；若要复用单独启动的
  仿真器，传 `start_sim:=false`。`bash scripts/run_mujoco.sh` 保留用于单独调试仿真器
  或测试（`run_tests.sh`/`verify_mujoco_sim.sh` 自行管理仿真器并传 `start_sim:=false`）。

#### 4.3.1 Guide 键盘操作

按下面顺序操作，Go2 会站起来并小跑：

1. `2` → 等约 **2–3 秒** → `2`：PASSIVE → FIXEDDOWN → FIXEDSTAND。
2. `4`：进入 TROTTING。
3. 连按 `W` 若干次加速（每次让 `ly` 增 0.05，最大目标速度约 0.4 m/s）；`S` 减速；
   `A/D` 横向；`J/L` 转向。
4. 空格：速度清零（停止平移/转向）。
5. `2`：TROTTING → FIXEDSTAND；`1`：回到 PASSIVE。

> 松键后速度指令保留（上游键盘节点设计），停止请按空格或 `2`。
> 第一次 `2` 后若时机太早，第二次 `2` 可能被忽略；等约 2–3 秒再按。
> 转向输入有死区：|rx| 需大于约 0.4 才会进入步态转向（键盘每次 `J/L` 也走同样映射）。
> 已知 TROTTING 大步/长时输入可能不稳，请先用小输入验证（见 §5.3 / todo.md）。

停止：在 launch 终端 `Ctrl+C`（会一并停止仿真器）；若后台残留：
`pgrep -af 'unitree_mujoco|ros2_control_node|ros2 launch'`，只结束确认属于本次测试的进程。

### 4.4 不用脚本的等价命令

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh    # ROS2 + install + FastDDS + Conan runenv（自动移除旧 /opt 路径）
ros2 launch unitree_guide_controller mujoco.launch.py \
  pkg_description:=go2_description use_rviz:=false
```

v0.0.3 起上面的 launch 默认也启动 MuJoCo；共享 bringup 实际执行
`~/quadruped_deps/unitree_mujoco/simulate/build/unitree_mujoco -r go2 -n lo -i 1
--bridge_rate 500`（参数来自 launch）。若只想单独运行仿真器，`scripts/run_mujoco.sh`
仍执行 `-r go2 -n lo -i 1`，bridge rate 取 external `simulate/config.yaml` 的
`bridge_rate_hz`（默认 500）。构建/运行必须使用 v0.0.2+ 的 Conan 环境；不要手工再
`export LD_LIBRARY_PATH=/opt/...`。

## 5. 自动测试与验收

> §5 为 v0.0.3 最终回归（29 项 pytest / 20 项 smoke，500 Hz；v0.0.3 追加验证见 §0.5 与 [docs/validation/v0.0.3/README.md](docs/validation/v0.0.3/README.md)）；v0.0.2 历史见 [docs/validation/v0.0.2/README.md](docs/validation/v0.0.2/README.md)。

### 5.1 完整 pytest 套件（新增）

```bash
cd ~/quadruped_ros2_control
bash scripts/run_tests.sh                       # 全部 29 项（约 4–5 分钟）
bash scripts/run_tests.sh -m "not integration"  # 17 项静态/契约测试（约 1 秒）
bash scripts/run_tests.sh -k trotting -vv       # 按关键字选测
```

- 测试代码：[`tests/`](tests/README.md)。需要完成 `setup_env.sh` + `build.sh`，WSLg
  `DISPLAY` 可用，并且**不能有另一个 `unitree_mujoco` 在跑**（Unitree domain 1 固定）。
- `scripts/run_tests.sh` 自动 source `env.sh`，默认 `ROS_DOMAIN_ID=43`
  （`QUADRUPED_TEST_ROS_DOMAIN_ID` 可覆盖）；不会碰手工会话的 ROS domain 0/42。
- 会话 fixture 自行启动/停止 MuJoCo 4.2.0 + 控制栈，只在 `test_01` 中确认
  `MuJoCo version 4.2.0`、Conan 链接与接口活性；日志/measurements 写入
  `build/test_v003/`。
- 为避开 v0.0.1 步态对前置物理状态的敏感性，**6 个 trot 方向测试各自重启**
  MuJoCo + 控制器（每个方向从全新状态开始）。重启日志按 `mujoco_runN.log` /
  `control_runN.log` 保存在 `build/test_v003/`，`measurements.jsonl` 记录每次
  前进/后退/侧移/转向的位移、yaw、倾角、qdot、gyro。
- 全套 29 项（17 静态 + 12 集成）：
  - **静态/契约 17**：Go2 xacro/URDF 关节与 link（默认顺序 FL, FR, RL, RR）、
    `<ros2_control>` 硬件的 12 关节命令/状态接口与 IMU/足力/里程计传感器接口、
    控制器管理器与 `unitree_guide_controller` 参数契约（`joints`/`down_pos`/
    `feet_names` 顺序与 `foot_force` 传感器顺序）、`imu_sensor_broadcaster`、
    两个 plugin XML、`mujoco.launch.py` 的 `pkg_description`/`use_rviz`/
    `control_executor` 默认值及 `USE_RVIZ=false` 系列、`CONTROL_EXECUTOR=multi`
    覆盖、已加载 MuJoCo 4.2.0（`ctypes`）、外部 Go2 配置、4.2.0 patch 已干净应用；
    v0.0.3 追加 500 Hz/RL 观测与推理描述/共享 launch/bridge-rate patch 断言。
  - **集成 12**：启动/版本/ROS 图/话题频率（`test_01` 还断言默认 SingleThreadedExecutor
    日志及 controller 实际 state/command interface 顺序为 FL, FR, RL, RR）；
    PASSIVE→FIXEDDOWN→FIXEDSTAND；
    FREE STAND 高度/俯仰/横滚/yaw 输入；SWING TEST 右前腿；BALANCE TEST 身体控制；
    TROTTING 前进、后退、左右侧移、左右转向；真实 `keyboard_input` 节点经 PTY
    输入 `2,2,4,W×10,Space,2` 并验证 FSM 与位移。
- 阈值/安全包络：`test_08` 用 `lx=±0.35 × 1.8 s`，`test_09` 用 `rx=±0.45 × 1.2 s`；
  这些是在本次 4.2.0 环境中反复跑通的安全输入。**不表示更大输入稳定**
  （见 `todo.md` §1）。

### 5.2 保留的 20 项 smoke 验收

```bash
bash scripts/verify_mujoco_sim.sh
```

自启停 MuJoCo + 无头控制栈，完成 PASSIVE→FIXEDDOWN→FIXEDSTAND→TROTTING→FIXEDSTAND，
检查接口、话题频率、姿态、步态运动、位移、日志顺序与进程存活，共 **20 项**。
日志与 `summary.json` 写入 `build/verify_v003/`（`ROS_DOMAIN_ID=42` 或
`QUADRUPED_VERIFY_ROS_DOMAIN_ID`）。

本次实测（2026-12-26 09:45 CST，20/20 PASS，约 34.7 s）：

| 指标 | 实测 |
|---|---|
| `/joint_states` → 505.8 Hz，IMU → 501.3 Hz | 通过（期望 500 ± 40 Hz） |
| 初始俯卧基座高度 → FIXEDSTAND 高度 | `z 0.117 → 0.386 m`；pitch `−0.030 rad` |
| 12 关节 FIXEDSTAND 姿态 | 全部在 `stand_pos` 容差内；平均 \|q̇\| = 0.016 rad/s |
| TROTTING 步态运动 | 平均 \|关节速度\| = 1.161 rad/s（阈值 > 0.5） |
| 小跑前进位移 | **+0.371 m**（dx `+0.370`, dy `+0.025`）；trot 后 `z = 0.400 m` |
| 回 FIXEDSTAND | 12 关节再次满足站立姿态；`z = 0.390 m` |
| 控制器/日志 | 三个控制器 active；无 FATAL；FSM 五段顺序正确；进程存活 |

### 5.3 本次 pytest 结果与已知限制

- 最终全量运行：**29 passed, 1 warning**（256.25 s，约 4 分 16 秒）；warning 来自 ROS2 xacro
  自身（Python 3.11 私有变量提示），不影响测试。原始输出、逐次运动测量与各会话
  日志见 [`docs/validation/v0.0.3/`](docs/validation/v0.0.3/README.md)（v0.0.2 归档在
  [`docs/validation/v0.0.2/`](docs/validation/v0.0.2/README.md)）。
- **TROTTING 稳定性**：完整套件多次运行中，较大/较长输入（如 `lx=±0.45 × 2.0 s`、
  `rx=±0.45 × 2.0 s`）曾导致偶发倒地；同一输入不同运行结果不一致。当前测试改用
  上面较小的安全包络，并在每个方向间重启，仅证明该包络下功能正确。根因/调参、
  跌倒检测与安全停控列入 [todo.md](todo.md) §1。
- 同时修复（测试发现）：TROTTING 进入/重新起步时清除 `d_yaw_cmd_past_` 并让步态
  从 phase 0 开始（原先相位取决于控制器启动后的系统时间）；`WaveGenerator` 的
  `switch_status_` 未初始化；sportmode 只读探针快速重复运行偶发 CycloneDDS 析构
  断言（改为打印后 `_Exit`）。
- **executor / CPU**：默认改为 SingleThreadedExecutor 后 29 项测试通过；A/B 对比
  显示 CPU 基本持平，收益是线程数 45→22（v0.0.2 的 1000 Hz 基线；500 Hz 下未重跑）；
  详见 §1.3、§5.5 与 [`executor_cpu_comparison.md`](docs/validation/v0.0.2/executor_cpu_comparison.md)。
- **关节顺序**：默认统一为 FL, FR, RL, RR；已同步 xacro、`ros2_control`、guide 参数、
  foot_force、控制器内部（含 Estimator 协方差块、WaveGenerator bias）与硬件名称映射；
  完整 29 项通过。`/joint_states.name` 顺序限制见 §1.4。

### 5.4 Conan 最小验证

```bash
bash scripts/conan_verify.sh
```

构建并运行 `conan/verify`，检查 `find_package(mujoco 4.2.0)`/`unitree_sdk2` 的
CMakeCache 指向 `build/conan`、`ldd`/`dladdr` 指向 `~/.conan2`，并实际运行 MuJoCo
模型 step 与 `ChannelFactory::Init/Release`。本次 **PASS**（日志见验证目录）。

### 5.5 Executor CPU 对比（追加）

```bash
bash scripts/run_executor_cpu_benchmark.sh --runs 3
# 也可对正在运行的栈实时看 1 行/秒：
python3 scripts/cpu_monitor.py --duration 30
```

- 同一 `quadruped_control_node` 二进制、`--executor single|multi` 两臂、3 trials/arm、
  每 trial 8 s FIXEDSTAND + 8 s TROTTING（`ly=0.25`），每 1 s 打印一行
  `controller / sim / rsp / launch / control / stack / host` CPU 与 `ctrl_threads`。
- 结论：**single 线程数 45→22，但 CPU 基本持平**（stand stack 76.96% vs 75.43%，
  trot 80.68% vs 80.83%，占单核；n=24；差异在 ±1–2 pp 噪声内）。1000 Hz
  controller_manager 更新线程和 sim/rsp 才是 CPU 大头，executor 只处理轻量回调。
- 完整表格、逐 trial 数据与解释：[`docs/validation/v0.0.2/executor_cpu_comparison.md`](docs/validation/v0.0.2/executor_cpu_comparison.md)；
  原始日志：`docs/validation/v0.0.2/executor_cpu/`；复跑见脚本顶部注释。
- 若要显著降低 CPU，下一步应评估 `controller_manager.update_rate`（1000 Hz）、
  `robot_state_publisher` 发布频率与仿真端渲染设置；本次没有擅自改动这些控制参数。

## 6. MuJoCo 4.2.0 详细说明

- 官方 release：`mujoco-4.2.0-linux-x86_64.tar.gz`，sha256
  `dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152`；
  官方 tar 已有 `lib/cmake/mujoco` 与 `libmujoco.so.4.2.0`（Conan recipe 从官方 tar
  重打包 headers/lib/CMake config；不打包 filament/simulate/studio，因为
  `unitree_mujoco` 只用 C++ SDK）。
- `unitree_mujoco@ace9423` 的 4.2.0 适配点（补丁 2 文件 +19/−18）：
  `MJDATA_POINTERS_PREAMBLE` 删除；删除 `mjOption::apirate` 的 API Rate UI 项；
  `mjv_moveCamera` 两处去掉 `mjvScene*` 实参；`mjWARN_VGEOMFULL` 同步逻辑改用
  `scn.status` + 一次 `mju_warning`；`!mjDISABLED(mjDSBL_ISLAND)`（4.2.0 语义）。
- 4.2.0 `unitree_mujoco` 实测：WSLg 窗口 1706×960 可见；lowstate 探针 12 s 收到
  10664 条（约 889 Hz）；foot_force/IMU 正常；E2E 配合 v0.0.1 控制栈，
  FIXEDSTAND z=0.386 m、2.5 s 前进 +0.284 m、无 sim warning/error。
- 模型兼容对比与详细数字见 [`docs/validation/v0.0.2/README.md`](docs/validation/v0.0.2/README.md)。

## 7. 目录与脚本

```text
controllers/unitree_guide_controller/   Unitree Guide FSM 控制器（主线）
controllers/rl_quadruped_controller/    RL 控制器（v0.0.3：观测队列/50Hz 采样/推理）
controllers/ocs2_quadruped_controller/  OCS2 控制器（可选，依赖未装/未验收）
hardwares/hardware_unitree_sdk2/        ros2_control SystemInterface <-> unitree_sdk2
descriptions/unitree/go2_description/   Go2 xacro / mesh / 控制参数 / RL 模型 / RViz 配置
descriptions/unitree/as2w_description/   AS2-W 官方 URDF + STL（v0.0.5 导入；集成待办见 todo.md）
libraries/quadruped_bringup/            v0.0.3 共享单命令 MuJoCo + controller launch
libraries/rl_inference/                 v0.0.3 Tensor/纯虚 InferenceBackend + Torch/ONNX/MNN
commands/keyboard_input/                键盘遥控节点（/control_input）
commands/rqt_rl_fsm_control/            rqt 手动控制页（一键 stand_up / 阻尼 / RL；无手柄）
commands/control_input_msgs/            Inputs 消息定义
libraries/controller_common/            FSM 基类与公共接口
scripts/
  env.sh                                ROS2 + workspace + FastDDS + 自动 Conan runtime
  setup_env.sh                          apt / pinned 源码 / 4.2.0 + bridge-rate patch / Conan / unitree_mujoco
  conan_install.sh                      创建 venv、conan create/install、生成 build/conan
  conan_verify.sh                       Conan 最小消费者 + ldd/运行验证
  conan_env.sh                          独立/备用 Conan runtime helper（通常不需要）
  conan_colcon.sh                       可选：独立 colcon + Conan 构建封装
  build.sh                              用 Conan toolchain 构建 v0.0.3 的 9 包（guide + bringup + RL/inference）
  run_mujoco.sh                         单独调试 unitree_mujoco（Go2, lo:1）；正常用 launch 自带
  run_control.sh                        v0.0.3 单命令：仿真器 + controller_manager + 控制器 + RViz
  run_keyboard.sh                       启动真实 keyboard_input 节点
  run_rqt_control.sh                    打开 rqt RL FSM Control 页（一键翻身站立/阻尼/趴下/RL/速度）
  cpu_monitor.py                        1 行/秒 CPU 监控（自动发现控制/仿真进程组）
  run_executor_cpu_benchmark.sh         single/multi executor A/B 基准（1 s CPU 日志）
  executor_cpu_benchmark.py             benchmark 实现（3 trials/arm，JSON/MD 汇总）
  run_tests.sh                          完整 pytest（默认 ROS domain 43）
  verify_mujoco_sim.sh / .py            保留的 20 项 smoke 验收（ROS domain 42）
  tools/sportmode_probe/                只读 rt/sportmodestate DDS 探针
  patches/unitree_mujoco_mujoco_4.2.0.patch   MuJoCo 4.2.0 兼容补丁
  patches/unitree_mujoco_bridge_rate.patch    v0.0.3 LowState/IMU bridge rate 配置补丁
tests/                                  pytest：17 静态/契约 + 12 MuJoCo 集成；RL observation gtest
conan/                                  Conan 2 recipes / consumer / lock / profile / evidence / README
docs/validation/v0.0.1/                 历史验收（MuJoCo 3.3.3）
docs/validation/v0.0.2/                 v0.0.2 验收摘要、pytest/verify/Conan 日志、测量
docs/validation/v0.0.3/                 v0.0.3 验收：单命令 launch、RL pipeline、500 Hz、gtest 日志
docs/images/                            实测截图（v0.0.1）
```

`source scripts/env.sh` 支持 bash 与 zsh：设置 ROS2 + 工作区 + FastDDS、`DISPLAY`
回退，并 source `build/conan/conanrun.sh`；若之前 shell 已带旧
`/opt/unitree_robotics/lib`、`/opt/mujoco/lib`，会从 `LD_LIBRARY_PATH` 移除。
`scripts/conan_env.sh` 是等价的备用 helper；正常流程只需 `source scripts/env.sh`。

## 8. 常见问题（Troubleshooting）

**`ros2: command not found` / `ROS_DISTRO` 为空**
先 `source scripts/env.sh`（或 `source /opt/ros/humble/setup.bash` + `source install/setup.bash`）。

**`setup_env.sh` 报找不到 `/opt/ros/humble`**
先安装 ROS2 Humble（Ubuntu 22.04 对应 Humble），再重跑。

**`build.sh` 说旧 build cache 不是 Conan toolchain**
从 v0.0.1 升级的旧产物：`rm -rf build install log`，再
`bash scripts/setup_env.sh && bash scripts/build.sh`（会重新生成 `build/conan`）。

**`find_package(mujoco)` / `unitree_sdk2` 找不到**
确认执行过 `bash scripts/conan_install.sh`，且 `build/conan/conan_toolchain.cmake` 存在；
`build.sh` 必须带 `-DCMAKE_TOOLCHAIN_FILE=.../build/conan/conan_toolchain.cmake`
（脚本已带）。不要手动把 CMake 指到 `/opt` 或 `/usr/local`；必要时运行
`bash scripts/conan_verify.sh` 检查 `*_DIR` 与 `ldd`。

**升级/修改 recipe 后 Conan 报错**
`CONAN_RELOCK=1 bash scripts/conan_install.sh`；之后重新 `bash scripts/build.sh`
（若清理了 `~/.conan2`，先重跑 `setup_env.sh` 或 `conan_install.sh`，再重新构建
`unitree_mujoco`）。修改缓存/`CONAN_HOME` 后生成文件中的绝对路径会失效。

**运行时仍加载到 `/opt` 或 `/usr/local` 的旧库**
`source scripts/env.sh` 后再查：
`ldd install/hardware_unitree_sdk2/lib/libhardware_unitree_sdk2.so | grep -E 'ddsc|mujoco'`
应指向 `~/.conan2/...`。若 shell 里额外 `export LD_LIBRARY_PATH=/opt/...` 或再
source 了旧 `env.sh`，把它去掉；`LD_LIBRARY_PATH` 优先于 RUNPATH。本机旧
`/opt`、`/usr/local`、`/etc/ld.so.conf.d/00-quadruped_ros2_control.conf` 未删除，
可手工清理；新流程不再创建它们。

**`unitree_mujoco` 编译报 4.2.0 相关错误**
确认使用的是 `scripts/setup_env.sh` 自动应用的
`scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`，且不要在 4.2.0 上套 v0.0.1 的
3.3.3 patch。手工检查：
`git -C ~/quadruped_deps/unitree_mujoco apply --reverse --check \
 ~/quadruped_ros2_control/scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`。

**pytest 启动失败：已有 `unitree_mujoco` 在运行 / 控制器未 active**
测试和 smoke 验收都需要独占 Unitree domain 1。先关闭手工仿真/控制栈；`pgrep -af
'unitree_mujoco|ros2_control_node|ros2 launch'` 确认没有残留。不要同时跑
`verify_mujoco_sim.sh` 与 `run_tests.sh`（两者 Unitree DDS 都用 domain 1）。

**TROTTING 转向没反应**
`|rx| < ~0.4` 时 `d_yaw_cmd` 低于 0.20 的步态起步阈值，FSM 仍在 TROTTING 但不会
迈步转向。用 `J/L` 多按几次，或发送更大的 `rx`；这是当前实现的已知死区。

**长时/大输入 TROTTING 偶发倒地**
已知限制，见 [todo.md](todo.md) §1；测试只使用 §5.3 的安全包络。保持小输入并留出
停止/站立时间；不要在没有跌倒保护的情况下做长时间高动态测试。

**控制栈处于 FIXEDSTAND 时重启仿真器后倒地**
已观察到启动瞬态；按流程先启动仿真器再启动控制栈（默认 PASSIVE），或重启后先发
`command=1` 回 PASSIVE 再站起。见 todo.md。

**窗口/WSLg 截图黑屏 / `selected interface "lo" is not multicast-capable` /
`No real-time kernel detected`**
均为 WSLg/回环/DDS 的预期提示，不影响仿真；WSLg 下 X11 `xwd`/`scrot` 抓不到 GL
帧缓冲，Windows 侧可正常看到窗口。无实时内核、仅做功能验收。

**controller spawner 报 “already loaded” / 找不到 `/controller_manager`**
通常是上一轮 `ros2 launch` 没退出；先在各终端 `Ctrl+C`，必要时只结束确认属于本次
测试的进程：
`pgrep -af 'ros2 launch unitree_guide_controller|ros2_control_node|unitree_mujoco|rviz2'`；
`kill -INT <PID>`（ros2 launch / ros2_control_node）/ `pkill -TERM -x unitree_mujoco`。

**有两个 MuJoCo 实例 / 收不到状态**
Unitree DDS 固定 `domain_id=1`、`lo`。同一 domain 同时开两个 `unitree_mujoco` 会互相
抢话题；验收/测试脚本会主动拒绝。只保留一个仿真器，或同时修改
`simulate/config.yaml` 与 `go2_description/xacro/ros2_control.xacro` 的 domain/interface。

**`/joint_states` 的 name 顺序和 FL, FR, RL, RR 不一致**
controller 收到的 state/command 接口与配置/xacro 默认顺序是 FL, FR, RL, RR（pytest
日志 `Joint state interface order...` 可查）；但上游 `joint_state_broadcaster`
2.54.1 用 `unordered_map` 生成 `/joint_states` 的 `joint_names_`，**该话题的 name
数组顺序不保证**（请按 name 取值）。需要严格固定 `/joint_states` 顺序时需替换/包装
broadcaster；本次未做。详见 §1.4。

**想切回多线程 executor / 对比 CPU**
默认 `bash scripts/run_control.sh` 使用 SingleThreadedExecutor；用
`bash scripts/run_control.sh control_executor:=multi` 或 `CONTROL_EXECUTOR=multi`
切回 multi。A/B 基准用 `bash scripts/run_executor_cpu_benchmark.sh --runs 3`；
监控运行中栈用 `python3 scripts/cpu_monitor.py --duration 30`。实测 single 并非
大幅降低 CPU（线程数减半，CPU 基本持平），详见 §1.3 / §5.5 与验证目录。

**键盘没反应 / 机器人一直按旧速度走**
`run_keyboard.sh` 需前台交互终端（单字符输入）；每次 `W/S/A/D` 只改变 0.05；
松键后速度保留，按空格归零；模式切换后等约 2 秒。

## 9. 后续规划

- 提升 TROTTING 鲁棒性并加跌倒检测/安全停控；扩展更多极限输入与长时测试。
- 接 CI（干净 Ubuntu/WSL 安装、pytest 自动门禁）、CI 缓存 Conan、故障注入与长时间稳定性。
- 适配更多机型、OCS2/RL、Gazebo/Isaac 和真实 Go2；清理旧 `/opt` `/usr/local` 遗留。
- 继续跟进 MuJoCo / unitree_mujoco 新版本与 4.2.0 补丁维护；其他未完成项见 [todo.md](todo.md)。
- v0.0.3 后续：OCS2 单命令实跑与验收；RL 策略质量与长时稳定性；其它策略的 ONNX/MNN 转换与精度对比；
  视觉/深度等多速率观测源（仅保留抽象与队列）；100 帧 500 Hz ring 与训练窗口对齐；`rl_inference` 依赖安装脚本/CI。

## 10. 参考与许可

- 上游仓库：[legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)；
  fork：[LsqyRobot/quadruped_ros2_control](https://github.com/LsqyRobot/quadruped_ros2_control)
- 仿真器：[legubiao/unitree_mujoco](https://github.com/legubiao/unitree_mujoco)
- SDK：[unitreerobotics/unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)
- [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) **4.2.0**
- [Conan 2](https://docs.conan.io/2/)；本仓库 Conan recipes/锁文件/证据见 [`conan/`](conan/README.md)
- 控制器来源：[unitreerobotics/unitree_guide](https://github.com/unitreerobotics/unitree_guide)，
  以及 [legged_control](https://github.com/qiayuanl/legged_control)、[rl_sar](https://github.com/fan-ziqi/rl_sar) 等。
- 许可：根目录 [LICENSE](LICENSE)（Apache-2.0）；第三方代码、模型与外部依赖归属见
  `LICENSES/`、各上游仓库及 `conan/recipes/*/licenses/`；原始论文/项目引用见上游 README。

---

**验证日期**：2026-12-26 · **分支**：`v0.0.2`（基于 `v0.0.1` 合并后的 main@36adc25）
· **自动验收**：pytest **29/29 PASS** · smoke **20/20 PASS** · Conan verify **PASS**
· **Executor A/B**：single 线程 45→22，CPU 与 multi 基本持平（见 §1.3）
· **默认关节顺序**：**FL, FR, RL, RR**（xacro / ros2_control / guide / 内部一致；见 §1.4）
· **验收详情**：[`docs/validation/v0.0.2/`](docs/validation/v0.0.2/README.md)
