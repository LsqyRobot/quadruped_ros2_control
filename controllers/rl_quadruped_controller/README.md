# RL Quadruped Controller

Unitree Go2 的 RL 控制器插件（`rl_quadruped_controller/LeggedGymController`），
由 `controller_manager` 加载。当前版本（v0.0.3+）的观测/推理流水线和推理后端抽象
见 [`libraries/rl_inference`](../../libraries/rl_inference/README.md) 与
[`docs/validation/v0.0.3`](../../docs/validation/v0.0.3/README.md)。

> 本轮起只维护 **RL 控制器**；OCS2 路径不再迭代/验收。

## 目录结构（头文件全部在 include/）

```text
include/rl_quadruped_controller/
  RlQuadrupedController.h           # controller_manager plugin 声明
  FSM/StateRL.h, StateFixedStand.h  # FSM 状态
  control/CtrlComponent.h,
          Estimator.h, LowPassFilter.h
  robot/QuadrupedRobot.h, RobotLeg.h
  observation/ObservationSource.h   # 观测源纯接口
  observation/ProprioceptiveObservation.h  # 本体观测（500 Hz 更新，100 帧队列）
  observation/ObservationQueue.h    # 泛型线程安全有界队列
  observation/ObservationHistory.h  # 后端无关历史（newest→oldest）
src/                                 # 仅 .cpp 实现
  RlQuadrupedController.cpp
  FSM/, control/, observation/, robot/
test/
  test_observation_pipeline.cpp     # queue/history gtest
```

约定：`.h/.hpp` 只能放在 `include/rl_quadruped_controller/` 下，`src/` 不持有头文件
（静态测试 `test_controller_manager_configuration` 会检查）。包内 include 使用
`rl_quadruped_controller/...` 路径；CMake 将 `include/` 安装到标准位置
（安装后为 `include/rl_quadruped_controller/...`），不再依赖 `src` include 路径。

## 构建

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
bash scripts/build.sh     # 构建 9 包（含 rl_inference、rl_quadruped_controller）
```

- 推理后端由 [`libraries/rl_inference`](../../libraries/rl_inference/README.md) 提供；
  libtorch / ONNX Runtime / MNN 是外部可选依赖，当前机器位于
  `~/quadruped_deps/{libtorch,onnxruntime,mnn}`；`rl_inference` CMake 自动发现。
- 只重编 RL 包：`colcon build --packages-select rl_quadruped_controller --symlink-install`
  （完整流程仍需 `scripts/env.sh` 的 Conan runtime）。

## 启动

```bash
source scripts/env.sh
# 一条命令启动 unitree_mujoco + controller_manager + RL 控制器 + broadcasters (+ RViz)
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description
# 无头 / 已有仿真器：
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false start_sim:=false
```

默认 `start_sim:=true` 会自行启动外部仿真器（`sim_startup_delay:=3.0` s 后起控制栈）；
已有仿真器时传 `start_sim:=false`。控制器默认进入 PASSIVE；用 `/control_input` 发送
`2 → 2 → 3`（PASSIVE→FIXEDDOWN→FIXEDSTAND→RL）进入 RL，见
[`scripts/tools/rl_pipeline_probe.py`](../../scripts/tools/rl_pipeline_probe.py)。

## 运行参数与观测/推理配置

`descriptions/unitree/go2_description/config/robot_control.yaml` →
`rl_quadruped_controller.ros__parameters`：

```yaml
update_rate: 500              # controller_manager 500 Hz；observation 更新频率随此
observation_rate_hz: 500.0
inference_rate_hz: 50.0       # 固定 50 Hz sampler + 50 Hz inference
observation_queue_size: 100   # 500 Hz ring（0.2 s；满后覆盖最旧帧）
inference_backend: "torch"    # torch | onnx | mnn
inference_model: ""           # 空=model_folder/config.yaml 的 model_name
model_folder: "himloco"
```

- 观测字段/顺序、history（标准 `{5..0}` 为 newest→oldest）、缩放/裁剪/hip-scale 与
  原 Torch 实现保持数值语义一致；`commands_scale` 仍按原实现
  `[lin_vel_scale, lin_vel_scale, ang_vel_scale]`。
- 当前默认 `torch` + `himloco.pt` 已实跑验证；`himloco.pt` 也已转换为
  `himloco.onnx` / `himloco.mnn`（转换脚本 `scripts/tools/convert_rl_policy.py`）。
  设 `inference_backend: "onnx"` 或 `"mnn"` 且 `inference_model: ""` 会自动选同 stem
  文件；三后端数值等价（ONNX max diff 9.7e-7、MNN 2.5e-6 vs Torch），ONNX/MNN 的
  RL probe 也已实跑（500 Hz updates、≈50 Hz 推理、300 次无错误）。证据见
  [`docs/validation/v0.0.3/rl_backends/`](../../docs/validation/v0.0.3/rl_backends/README.md)。
  其它 `model_folder` 仍需自行转换。
- 队列统计里的 `obs_dropped` 是 500 Hz ring 覆盖旧帧的计数，不是推理丢帧。

## 测试

```bash
source scripts/env.sh
bash scripts/run_tests.sh -m "not integration"      # 含 RL header 布局契约
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
bash scripts/run_rl_pipeline_probe.sh               # 进入 RL，打印 500/50/50 Hz 统计
```

当前验证边界：观测/推理链路（FSM 进入 RL、500 Hz 更新、50 Hz 采样/推理、Torch/himloco）
已实测；RL 策略质量、长时稳定性、ONNX/MNN 完整 RL 实跑、`use_rl_thread:false` 同步路径
与视觉观测源尚未验收。完整记录见 [`docs/validation/v0.0.3/README.md`](../../docs/validation/v0.0.3/README.md)。
