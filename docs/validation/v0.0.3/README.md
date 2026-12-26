# v0.0.3 实测记录 — 单命令 bringup / RL 观测与推理抽象 / 500 Hz 频率统一

- 日期：2026-12-26（Asia/Shanghai）
- 分支：`v0.0.3`；基线 `main@5b95fd5`（v0.0.2 已合并）
- 环境：WSL2 Ubuntu 22.04.5、ROS2 Humble、GCC 11.4、CMake 3.22.1、Python 3.10.12、
  pytest 6.2.5、MuJoCo 4.2.0 / Conan 2.36.0；RL 可选依赖：libtorch 2.5.0（CPU，ABI1）、
  ONNX Runtime 1.18.1、MNN 3.0.0，位于 `~/quadruped_deps/{libtorch,onnxruntime,mnn}`
- 本轮目标：单命令启动 MuJoCo + 任意 controller 插件；RL 本体观测 500 Hz 更新 →
  50 Hz 带锁采样/100 帧队列 → 50 Hz 推理；推理后端抽象（Torch/ONNX/MNN，YAML 选择）；
  核查并对齐 IMU 发布频率与 MuJoCo bridge 频率。

## 结果摘要

| 验收项 | 结果 | 证据 |
|---|---|---|
| 完整 pytest 套件 | **29 passed, 1 warning**（256.25 s，4 分 16 秒；17 静态/契约 + 12 集成） | [pytest.log](pytest.log)、[measurements.jsonl](measurements.jsonl)、[session_logs/](session_logs/) |
| 保留的 20 项 smoke 验收 | **20 / 20 PASS**（34.7 s；`/joint_states` 505.8 Hz、IMU 501.3 Hz，期望 500 ± 40） | [verify_mujoco_sim.log](verify_mujoco_sim.log)、[verify_summary.json](verify_summary.json) |
| 单命令 launch（guide / RL） | 默认 `start_sim:=true` 一次拉起仿真器 + 控制栈，controller active，SIGINT 后无残留进程 | [launch/guide_single_command.log](launch/guide_single_command.log)、[launch/rl_single_command.log](launch/rl_single_command.log) |
| RL 流水线（Torch + himloco） | updates **500.0 Hz**；sampled/inference **49.5–50.4 Hz（2 s 窗口统计，均值 ≈50）**；100 帧队列满载；300 次推理无错误 | [rl_pipeline/control.log](rl_pipeline/control.log)、[rl_pipeline/stats.txt](rl_pipeline/stats.txt) |
| 观测/历史抽象 | gtest 5/5 通过（100 帧 ring、覆盖语义、latest-wins、history newest→oldest） | [colcon_test.log](colcon_test.log) |
| 推理后端 `rl_inference` | **available: [torch, onnx, mnn]**；4 个 gtest 套件 19 cases 全通过；himloco 三后端数值等价；ONNX/MNN RL probe 各 300 次推理通过 | [colcon_test.log](colcon_test.log)、[rl_backends/README.md](rl_backends/README.md) |
| 构建 | **9 packages finished**（新增 `quadruped_bringup`、`rl_inference`、`rl_quadruped_controller`） | [build.log](build.log) |
| IMU 频率核查 | v0.0.2 实测 1000.2 Hz（IMU）/ 1000.0 Hz（joint_states）；v0.0.3 实测均约 501 Hz | [imu_rate_evidence.txt](imu_rate_evidence.txt)、[verify_summary.json](verify_summary.json) |

`colcon test-result`：0 errors, 0 failures, 0 skipped；gtest XML 计数
`rl_inference` 19 cases + `rl_quadruped_controller` 5 cases（4+1 个 gtest 套件）。

## 1. 单命令 launch（guide / RL / OCS2 共享 bringup）

新增共享包 [`libraries/quadruped_bringup`](../../../libraries/quadruped_bringup/README.md)，
`launch/mujoco.launch.py` 负责：外部 `unitree_mujoco`（可选）→ `robot_state_publisher` →
controller_manager（guide 为本地 `quadruped_control_node --executor single|multi`；
OCS2/RL 为 stock `controller_manager/ros2_control_node`）→ `joint_state_broadcaster` →
`imu_sensor_broadcaster` → 选中的 controller spawner → 可选 RViz。

- 三个控制器包的 `launch/mujoco.launch.py` 现在是薄包装，默认 `controller` 分别为
  `unitree_guide_controller` / `ocs2_quadruped_controller` / `rl_quadruped_controller`；
  `ros2 launch <controller> mujoco.launch.py pkg_description:=go2_description` 即可
  **一条命令**启动 MuJoCo + 该 controller（默认 `start_sim:=true`，仿真器先起、
  `sim_startup_delay:=3.0` 秒后起控制栈）。
- 默认及可调参数：`pkg_description`、`controller`、`start_sim`、`sim_robot`、
  `sim_domain_id`、`sim_interface`、`bridge_rate_hz`、`sim_startup_delay`、`use_rviz`、
  `control_executor`。`start_sim:=false` 用于已有仿真器；pytest/harness 与 smoke
  自行管理仿真器并传 `start_sim:=false`。
- guide 仍默认 SingleThreadedExecutor；`control_executor:=multi` / `CONTROL_EXECUTOR=multi`
  回退逻辑保留，并由静态测试断言。
- `scripts/run_control.sh` 现在也自动起仿真器；`scripts/run_mujoco.sh` 保留为单独调试
  仿真器/测试；键盘仍是第二个终端（`scripts/run_keyboard.sh`）。
- 实测：
  - guide：`ros2 launch unitree_guide_controller mujoco.launch.py ... use_rviz:=false`
    一次启动 sim + `quadruped_control_node`（500 Hz）+ 三个 active controller；
    `Ctrl+C` 后无残留 sim/controller；见 [launch/guide_single_command.log](launch/guide_single_command.log)。
  - RL：`ros2 launch rl_quadruped_controller mujoco.launch.py ... use_rviz:=false`
    一次启动 sim + stock `ros2_control_node` + RL；日志显示 `available: [torch, onnx, mnn]`、
    `Loaded RL model ...himloco.pt (1 inputs, 1 outputs)`、`Configured and activated rl_quadruped_controller`；
    见 [launch/rl_single_command.log](launch/rl_single_command.log)。
  - 注：launch 测试用 `timeout --signal=INT 24/30s` 自动收尾，所以日志尾部有
    `process has died ... exit code -2`（SIGINT 的正常结果）；随后无残留进程。
  - OCS2 的 wrapper 已切到同一 bringup，但本机缺 OCS2/qpOASES 等依赖、未构建/未实跑，
    见「已知限制」。
- 单命令下 IMU/状态频率与 guide/RL 行为由 29 项 pytest 与 20 项 smoke 回归（见下）。

## 2. RL 本体观测 → 50 Hz 推理流水线

实现文件：
`controllers/rl_quadruped_controller/include/rl_quadruped_controller/observation/`
（`ObservationSource.h`、`ProprioceptiveObservation.h`、`ObservationQueue.h`、
`ObservationHistory.h`）与 `src/observation/`，以及重写的 `StateRL.{h,cpp}`。

数据流（threaded 默认，`use_rl_thread: true`）：

1. **500 Hz 更新**：controller_manager 500 Hz 调用 `StateRL::run()`。每拍
   `captureProprioceptiveFrame()` 生成 `ProprioceptiveFrame`（IMU 四元数/角速度/加速度、
   12 关节 q/dq、commands、上一动作、估计线速度），`ProprioceptiveObservation::update()`
   在互斥锁下写入 **有界 ring buffer，容量默认 100 帧**。
2. **50 Hz sampler**：独立 sampler 线程按 `inference_rate_hz`（默认 50）固定节拍唤醒，
   锁内 `latest()` 取最新一帧，推入容量 100 的 inference input queue；
   两线程通过容量 100 的队列 + mutex 解耦。
3. **50 Hz inference**：独立 inference 线程 `popLatest()` latest-wins 消费，执行
   `InferenceBackend::infer()`；缩放/裁剪/历史/hip scale/动作→位置+Kp+Kd 后处理与
   backend 无关；用 `command_mutex_` 写回命令，controller 线程每拍读取并写 ROS 命令。
   `use_rl_thread: false` 保留同步 50 Hz 降级路径（代码保留、未单独实跑）。
4. **队列语义**：500 Hz×100 帧 ring = 0.2 s 高频率窗口；写满后覆盖最旧帧。
   日志里的 `obs_dropped` 是**被覆盖的旧帧计数**（`obs_queue=100/100` 时属正常），
   不是推理丢帧：50 Hz sampler 只取最新帧，inference 每次成功运行。

配置（`descriptions/unitree/go2_description/config/robot_control.yaml` →
`rl_quadruped_controller.ros__parameters`）：

```yaml
update_rate: 500
observation_rate_hz: 500.0
inference_rate_hz: 50.0
observation_queue_size: 100
inference_backend: "torch"   # torch | onnx | mnn
inference_model: ""          # 空 = model_folder/config.yaml 的 model_name
```

抽象与未来视觉：`ObservationSource` 是纯接口（name/rateHz/queueCapacity/计数），
`ProprioceptiveObservation` 是本体观测实现；`ObservationQueue<T>` 为泛型线程安全有界队列，
`ObservationHistory` 为后端无关历史（标准 `{5..0}` 按旧 torch buffer 语义为
newest→oldest）。未来视觉（如 10/50 Hz 深度图）可实现 `ObservationSource` 并使用自己的
`ObservationQueue<T>`；推理仍固定 50 Hz（当前未实现相机/深度源与跨源对齐/融合）。
`observation_rate_hz` 低于 controller tick 时按配置限频、高于 tick 时以 tick 为上限并告警；
`bridge_rate_hz` 与 `robot_control.yaml` 的 `controller_manager.update_rate` 不一致时 bringup
启动日志警告；推理输出必须为唯一 `[1,12]` 张量（多输出时要求名字含 `action`），否则报错。

实测（`scripts/run_rl_pipeline_probe.sh`，himloco.pt + torch；日志
[rl_pipeline/control.log](rl_pipeline/control.log)）：

```
RL inference: requested backend 'torch'; available: [torch, onnx, mnn]
Loaded RL model '.../himloco.pt' (1 inputs, 1 outputs)
RL observation pipeline started: threaded, target update 500.0 Hz, sample/inference 50.0 Hz, queue 100 frames
RL observation pipeline stats: updates=500.0 Hz, sampled=49.5 Hz, inference=49.5 Hz,
  obs_queue=100/100, sampled_queue=0/100, obs_updates=1000, obs_dropped=900, inference_runs=99, backend=torch
RL observation pipeline stats: updates=500.0 Hz, sampled=50.4 Hz, inference=50.4 Hz, ...
  obs_updates=2001, obs_dropped=1901, inference_runs=200
RL observation pipeline stats: updates=500.0 Hz, sampled=50.0 Hz, inference=50.0 Hz, ...
  obs_updates=3002, obs_dropped=2902, inference_runs=300
```

FSM：`passive → fixed down → fixed stand → rl`；6 s RL 期间 300 次推理、无 `RL inference failed`。

## 3. 推理后端抽象 `rl_inference`

- 新包 [`libraries/rl_inference`](../../../libraries/rl_inference/README.md)：
  `include/rl_inference/inference_backend.hpp` 定义 `Tensor{name, shape, data}`、
  `InferenceRequest`、`InferenceResult` 与**纯虚** `InferenceBackend`
  （`name`, `inputNames`, `outputNames`, `load`, `infer`）；`createInferenceBackend(name)` /
  `availableInferenceBackends()` 为工厂/发现接口。错误约定：未知或未编译后端 >
  `runtime_error` 列出可用后端；`load()` 失败带 backend+路径；`infer()` 前必须 load。
- 可选后端（CMake 按依赖发现条件编译，依赖缺失时包仍可构建）：
  | YAML `inference_backend` | 依赖 | 模型 | 当前状态 |
  |---|---|---|---|
  | `torch` | libtorch 2.5.0 CPU，ABI1 | `.pt` TorchScript（himloco 等） | 已启用；RL 实跑验证 |
  | `onnx` | ONNX Runtime 1.18.1 | `.onnx` | 已启用；himloco 转换 + 数值等价 + RL 实跑 |
  | `mnn` | MNN 3.0.0 | `.mnn` | 已启用；himloco 转换 + 数值等价 + RL 实跑 |
  当前环境三后端均编译；RL 启动日志 `available: [torch, onnx, mnn]`。
- **追加（2026-12-26）：`himloco.pt` 已转换为 `himloco.onnx` / `himloco.mnn` 并随仓库提供**
  （`scripts/tools/convert_rl_policy.py`；ONNX opset 17；MNN 3.0.0 MNNConvert 3.0.0）。
  `inference_backend: onnx|mnn` 且 `inference_model: ""` 时自动使用同 stem 的转换文件；
  `inference_model` 仍可显式覆盖 `model_name`。三后端对同一输入的 max diff：
  ONNX **9.69e-7**、MNN **2.50e-6**（vs Torch）；ONNX/MNN 的 RL probe 各 300 次推理，
  updates 500 Hz、sampled/inference 49.9–50.0 Hz，均无错误。详见
  [`rl_backends/README.md`](rl_backends/README.md)。**仍未验证策略质量/长时稳定性；
  未转换其它 model_folder 的策略。**
- 测试：`colcon test --packages-select rl_inference rl_quadruped_controller` →
  `rl_inference` 4 套件 19 cases（factory/Torch/ONNX/MNN，含 himloco 数值等价与多输出
  测试）、`test_observation_pipeline` 5 cases 全通过；`colcon test-result` 0 failures。
- 依赖位置：`~/quadruped_deps/{libtorch,onnxruntime,mnn}`（可选
  `source ~/quadruped_deps/inference_env.sh`）；`rl_inference/CMakeLists.txt` 通过
  `QUADRUPED_DEPS_ROOT` / `Torch_DIR` / `ONNXRUNTIME_ROOT` / `MNN_ROOT` 发现并设置 RPATH。
  `setup_env.sh` **尚未自动下载** 这三个可选依赖；当前机器已手工安装（版本/哈希见
  `~/quadruped_deps/inference_verify/REPORT.md`）。

## 4. IMU / 状态发布频率核查与 500 Hz 统一

- **v0.0.2 实测不是 500 Hz**：高频率采样探针（3 s，紧凑 spin）测得
  `/imu_sensor_broadcaster/imu` **1000.2 Hz**（3001 msgs/3.001 s）、`/joint_states`
  **1000.0 Hz**（3000/3.000 s），不是 500。根因：`imu_sensor_broadcaster` 2.54.1 无
  `publish_rate` 参数，按 controller_manager 每次 `update()` 发布；v0.0.2
  `controller_manager.update_rate=1000`；外部 `unitree_mujoco` bridge 的
  `RecurrentThread` 硬编码 1000 µs（1000 Hz）。旧 verify 报的 24.8/23.8 Hz 是驱动以
  50 Hz spin 少算，测量方法已修正。
- **v0.0.3 统一为 500 Hz**：
  - `robot_control.yaml`: `controller_manager.update_rate: 500`；guide/RL `update_rate: 500`
    （OCS2 原本 500）；`imu_sensor_broadcaster` 随之 500 Hz（stock 行为）。
  - 外部 unitree_mujoco：新增
    [`scripts/patches/unitree_mujoco_bridge_rate.patch`](../../../scripts/patches/unitree_mujoco_bridge_rate.patch)，
    给 `SimulationConfig` 增加 `bridge_rate_hz`（YAML 可配置，默认 500）、CLI
    `--bridge_rate`，bridge `RecurrentThread` 间隔由它计算；`setup_env.sh` 自动应用 patch
    并写入 `simulate/config.yaml: bridge_rate_hz: 500`；共享 launch 传
    `--bridge_rate <bridge_rate_hz>`（默认 500），`scripts/run_mujoco.sh` 使用 config。
  - 静态测试断言 `controller_manager.update_rate == 500`、外部
    `bridge_rate_hz == 500`、二者相等、launch `bridge_rate_hz` 默认 500、RL
    `observation_rate_hz == 500.0`。
- 实测（v0.0.3 smoke，500±40 Hz 阈值）：`/joint_states` **505.8 Hz**、IMU **501.3 Hz**；
  另一次紧凑探针 500.0/500.0 Hz。详见 [verify_summary.json](verify_summary.json) 与
  [imu_rate_evidence.txt](imu_rate_evidence.txt)。
- 修改频率时必须同时改 `controller_manager.update_rate`（或使用 `update_rate:=...`）与
  launch `bridge_rate_hz`（以及 external `simulate/config.yaml`）；`imu_sensor_broadcaster`
  自身无独立 rate 参数。`/joint_states.name` 顺序仍由上游 `unordered_map` 决定（v0.0.2
  §1.4 的限制未变）。

## 5. 测试与复现命令

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh

bash scripts/build.sh                 # 9 packages（含 quadruped_bringup / rl_inference / rl_quadruped_controller）
bash scripts/run_tests.sh             # pytest 29（17 静态 + 12 集成；本目录 pytest.log）
bash scripts/verify_mujoco_sim.sh     # 20 项 smoke；本目录 verify_mujoco_sim.log
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
colcon test-result --verbose          # C++ gtest；本目录 colcon_test*.log
bash scripts/run_rl_pipeline_probe.sh # RL 500 Hz 观测/50 Hz 推理；build/rl_pipeline_probe/
```

- `run_tests.sh` / harness 仍启动独立的 MuJoCo + 控制栈，但 `run_control.sh` 调用带
  `start_sim:=false`（避免与单命令 launch 重复起 sim）；ROS domain 43，artifact
  `build/test_v003/`。smoke 使用 domain 42，artifact `build/verify_v003/`。
- 完整 pytest：**29 passed, 1 warning in 256.25s (0:04:16)**；唯一 warning 是 xacro
  在 Python 3.11 的私有变量提示。静态 17 项增加 500 Hz/RL/launch/patch 断言；集成 12 项
  按名称验证姿态/腿行为，不依赖 `/joint_states.name` 顺序。
- smoke：**20 / 20 PASS**，2026-12-26T01:44:44Z–01:45:18Z（34.7 s；本地 09:44–09:45 CST）。
  key metrics：joint_states 505.8 Hz、IMU 501.3 Hz；stand qdot 0.0164 rad/s；
  trot qdot 1.161 rad/s；前进 dx +0.370 m、dy +0.025 m；trot 后 z 0.400 m；
  回 FIXEDSTAND z 0.390 m。
- C++：`colcon test-result` 0 failures, 0 skipped；gtest：`rl_inference` 19 cases
  （factory 6、torch 4、onnx 5、mnn 4）+ observation pipeline 5 cases 全部通过。

## 6. 已知限制 / 未验收

- **OCS2**：launch 已切到共享 bringup，但 OCS2 / qpOASES / convex_plane_decomposition 等
  依赖未安装、未构建、未实跑；OCS2 静态 `urdf/robot.urdf` 的旧关节顺序也未统一。
- **RL 验证 Torch/ONNX/MNN + himloco 的数值等价与观测/推理链路**（FSM 进入、
  500/50/50 Hz、无推理错误；ONNX/MNN 各 300 次推理）；未验证策略质量、连续运行/长时
  稳定性、跌倒边界；其它 model_folder 的 ONNX/MNN 模型未转换；
  `use_rl_thread:false` 同步降级路径未单独实跑。
- **ONNX/MNN 转换依赖未自动化**：转换用 env_isaaclab 的 torch 2.7/onnx 1.20 与源码构建的
  MNNConvert（`-DMNN_BUILD_CONVERTER=ON`）；转换脚本可复现，但 MNNConvert 二进制未入库。
  MNNConvert 对 ONNX Clip 打印过 `Clip_output_0 has empty input` 警告，转换成功且数值
  对比通过（见 [rl_backends/README.md](rl_backends/README.md)）。
- **视觉/深度等观测量未实现**：只保留 `ObservationSource` + 泛型 `ObservationQueue<T>`；
  无相机/深度源、无跨源时间对齐/融合；推理固定 50 Hz。
- **队列窗口**：500 Hz×100 帧 = 0.2 s ring，满后覆盖最旧帧（`obs_dropped` 为覆盖计数）；
  若训练需要 50 Hz×100 帧（2 s）或更长历史，需按模型重新设计采样/缓存策略。
- **500 Hz 下稳定性与 CPU 未全面重测**：完整 29 项在 500 Hz 下通过；但 v0.0.2 的 CPU A/B
  是 1000 Hz 数据、未重跑；TROTTING 仍是安全输入包络，不宣称任意输入稳定。
- **推理依赖安装未自动化**：libtorch/ONNX Runtime/MNN 目前手工放到 `~/quadruped_deps`；
  `setup_env.sh` 不下载它们（缺失时 `rl_inference` 仍可构建，只是对应后端不可用）。
- 未验收路线（Gazebo、其他机型、真实 Go2、OCS2/RL 的完整验收）与 `/joint_states.name`
  顺序限制同 v0.0.2；旧序遗留文件未改。
- 单命令 launch 使用固定 `sim_startup_delay:=3.0` 秒（无就绪探针），冷启动较慢时可调大；
  `start_sim:=false` 时由调用方保证仿真器已就绪。
- 单命令 launch 的 `unitree_mujoco` 是外部进程，需要 `source scripts/env.sh`（Conan
  运行环境）与 WSLg/`DISPLAY`；launch 自动收尾时 `unitree_mujoco` 以 SIGINT 退出，
  日志可能显示 exit code -2（正常信号终止），没有残留进程。

## 7. 证据索引

| 文件 | 内容 |
|---|---|
| [pytest.log](pytest.log) | v0.0.3 全量 pytest 原始输出（29 passed，256.25 s） |
| [measurements.jsonl](measurements.jsonl) | 6 个 trot 方向原始测量（v0.0.3，500 Hz） |
| [session_logs/](session_logs/) | 7 组 mujoco/control 会话日志 + keyboard.typescript + probe_build.log |
| [verify_mujoco_sim.log](verify_mujoco_sim.log) / [verify_summary.json](verify_summary.json) | 20 项 smoke 原始输出 / 指标（joint_states 505.8 Hz、IMU 501.3 Hz） |
| [rl_pipeline/control.log](rl_pipeline/control.log) / [stats.txt](rl_pipeline/stats.txt) | RL 观测/推理流水线 probe 原始日志与统计行（Torch） |
| [rl_backends/README.md](rl_backends/README.md) | himloco.pt→ONNX/MNN 转换、三后端数值等价（max diff）与 ONNX/MNN RL probe 记录 |
| [rl_backends/onnx/](rl_backends/onnx/)、[rl_backends/mnn/](rl_backends/mnn/) | ONNX/MNN 后端 RL probe 的 control/mujoco 与统计日志 |
| [rl_backends/compare_backends.txt](rl_backends/compare_backends.txt) | 三后端同一随机输入的输出/最大误差比较 |
| [launch/guide_single_command.log](launch/guide_single_command.log)、[launch/rl_single_command.log](launch/rl_single_command.log) | 单命令 launch（guide/RL）自动验证日志 |
| [build.log](build.log) | `scripts/build.sh` 最终 9 包构建日志 |
| [colcon_test.log](colcon_test.log)、[colcon_test_result.log](colcon_test_result.log)、[rl_inference_gtest.log](rl_inference_gtest.log) | C++/gtest 运行与结果（0 failures, 0 skipped） |
| [imu_rate_evidence.txt](imu_rate_evidence.txt) | v0.0.2 1000 Hz 实测、根因、v0.0.3 500 Hz 配置/实测对照 |
| [`libraries/rl_inference/README.md`](../../../libraries/rl_inference/README.md) | Tensor/纯虚接口/三后端/构建与 API 说明 |
| [`libraries/quadruped_bringup/README.md`](../../../libraries/quadruped_bringup/README.md) | 共享单命令 launch 参数与用法 |
| [`scripts/run_rl_pipeline_probe.sh`](../../../scripts/run_rl_pipeline_probe.sh) | 可复跑 RL FSM + 观测/推理 probe |

> 说明：原始日志中的日期/时间、PID、Conan/依赖绝对路径是本机 2026-12-26 快照；
> v0.0.2 历史日志仍保留在 `docs/validation/v0.0.2/`，未修改。
