# 测试套件

从仓库根目录通过 `scripts/run_tests.sh` 运行 pytest：**32 项 = 20 项静态/契约 + 12 项 MuJoCo
4.2.0 集成**（集成需要 WSLg）。另有两包 C++ gtest（**38 cases / colcon 45 tests**）。

默认关节/腿顺序为 **FL, FR, RL, RR**。静态测试断言 xacro、`ros2_control` 接口、guide
`joints`/`down_pos`/`feet_names` 与 `foot_force` 顺序；`test_01` 还断言 controller 实际收到的
interface order 日志严格为该顺序。注意：官方 `joint_state_broadcaster` 用 `unordered_map`
生成 `/joint_states.name`，**话题 name 数组顺序不保证**（值按 name 正确）；不要用话题数组
顺序做断言。

```bash
cd ~/quadruped_ros2_control
bash scripts/run_tests.sh                       # 全部（约 4–5 分钟）
bash scripts/run_tests.sh -m "not integration"  # 仅静态/契约（约 1 秒）
bash scripts/run_tests.sh -k "test_09 or test_08" -vv
```

前置：已执行 `setup_env.sh` / `build.sh`；`DISPLAY` 可用；没有其它 `unitree_mujoco` 在运行。
`run_tests.sh` 会 source `env.sh` 并设 `ROS_DOMAIN_ID=43`（`QUADRUPED_TEST_ROS_DOMAIN_ID`
可覆盖）；Unitree DDS 仍固定 `lo` / domain 1。测试不修改仓库文件；产物写到 `build/test_v003/`。

## 文件

| 文件 | 作用 |
|---|---|
| `conftest.py` | 会话级 `stack` fixture：一次性启动/停止 MuJoCo 4.2.0 + 控制栈；失败清理 |
| `harness.py` | `MujocoStack`：启停、`control_executor=single|multi`、`/control_input` 发布、`/joint_states`/IMU 采样、FSM 日志解析、`rt/sportmodestate` 只读探针、安全复位/重启、measurements |
| `test_static_config.py` | 20 项：xacro/URDF、hardware 接口/传感器、controller_manager 与 guide 参数、IMU broadcaster、plugin XML、launch 参数、MuJoCo 4.2.0、外部 Go2 配置、4.2.0 patch；以及 RL/状态机/rqt/统一控制输入/PS5 契约（见下） |
| `test_mujoco_e2e.py` | 9 个测试函数（11 收集项）：PASSIVE→FIXEDDOWN→FIXEDSTAND、FREE STAND、SWING TEST、BALANCE TEST、TROTTING 前进/后退/侧移×2/转向×2；含启动/版本/接口/话题频率、默认 SingleThreadedExecutor 与接口顺序 |
| `test_keyboard_teleop.py` | 真实 `keyboard_input` 节点经伪终端：`2,2,4,W×10,Space,2`，验证 FSM 与前进位移 |
| `../pytest.ini` | `testpaths`、Markers（`integration`） |

## 静态 / 契约断言（`test_static_config.py`，20 项）

- Go2 xacro/URDF 关节与 link（默认 FL, FR, RL, RR）、12 关节 hardware 命令/状态接口与
  IMU/足力/里程计传感器接口、guide 参数（`joints`/`down_pos`/`feet_names`/`foot_force` 顺序）、
  `imu_sensor_broadcaster`、plugin XML、`mujoco.launch.py` 参数（`use_rviz`、
  `control_executor`、`CONTROL_EXECUTOR=multi`）、MuJoCo 4.2.0 运行时版本、外部 Go2 配置、
  4.2.0 patch 已应用、bridge-rate patch。
- **RL 当前契约**：`controller_manager.update_rate == 500`；RL 头文件都在
  `include/rl_quadruped_controller/`（`src/` 无 `.h/.hpp`）；`observation_rate_hz == 500.0`、
  `inference_rate_hz == 50.0`、`observation_queue_size == 100`、`inference_backend == "onnx"`、
  `inference_model == ""`；`config/{onnx,pytorch,mnn}` 布局与 walk_natural/himloco/legged_gym/robot_lab/
  stand_up 资产。
- **当前模型/FSM 契约**：`policy_models.rl.folder == "walk_natural"`（v0.0.8；himloco 为 legacy）、`stand.folder == "stand_up"`、
  `joint_order` 是 `joints` 的排列；`PolicyModelConfig.h`/`RLModelManager.h`/`PolicyState.h`/
  `PolicyTransition.h` 存在，无 `Estimator.h`；stand_up manifest 的 `controller_joint_order ==
  joints`、类型分组 `joint_order`、42 维/term 历史、`action_scale=0.5`、EMA 0.6、
  `auto_stand_to_rl=true`；`fall_recovery` 默认 enabled=true / gz=-0.5 / hold=0.4 /
  damping=0.6。
- **统一控制输入契约**：`test_unified_control_input_contract` 断言 `Inputs.msg` 精确为
  `std_msgs/Header header` + `uint8 command` + `geometry_msgs/Twist twist`（旧 `lx/ly/rx/ry`
  字段不存在）、CMake/package 依赖 `std_msgs`+`geometry_msgs`、RL `PolicyState.cpp` 直接读取
  `twist.linear.x/y` + `twist.angular.z`（无轴翻转），以及 rqt/keyboard/joystick/unitree
  joystick/probe/random demo/verify/harness 都填 `header.stamp`/`frame_id` 并使用 `twist` 字段。
- **PS5 手柄契约**：`test_ps5_control_contract` 断言 Windows 桥（HID report 0x01 / VID 054C /
  PID 0CE6 / `data[8]` buttons_low）、WSL node（`StandUp.Goal()`、`/rl_quadruped_controller/stand_up`、
  `L2+X -> StandUp Action goal`、`fsm_state` 订阅 + L2+X 状态分支（RL→FIXEDDOWN `command=2`）、
  vx=ly / vy=-lx / rz=-rx 映射）和启动脚本/文档存在（含一键 `run_ps5_joystick.sh` 的
  `--no-stack/--no-bridge` 与自动启动逻辑）。
  **运行验证**（不在 pytest 内）：实际 Windows HID 读取 + UDP 到 WSL node 已测；MuJoCo 下用
  同格式 UDP 合成 L2+X/摇杆/L2+O：PASSIVE→StandUp→RL、RL L2+X→FIXEDDOWN、FIXEDDOWN L2+X→
  StandUp、vx=0.6 前向 4 s dx≈1.09 m、L2+O→PASSIVE 全通过。
- **3 状态 + Action 契约**：控制器源码不含 `FSMStateName::FIXEDSTAND`；RL 包无
  `StateFixedStand.{h,cpp}` 且有 `StateRL.cpp`；`/rl_quadruped_controller/stand_up` action
  server 与 `/rl_quadruped_controller/rl_phase` 发布；`control_input_msgs/action/StandUp.action`
  存在且 CMakeLists 引用；rqt 页使用 `control_input_msgs.action.StandUp` +
  `ActionClient`、订阅 `rl_phase`、显示 3 状态。
- `test_unitree_mujoco_go2_config`：外部 `simulate/config.yaml` 的
  `bridge_rate_hz == 500`，且等于 controller_manager.update_rate。
- `test_unitree_mujoco_4_2_0_patch_is_applied`：4.2.0 与 bridge-rate patch 已干净应用。
- `test_launch_arguments_default_to_rviz_and_go2`：guide/RL wrapper 的共享 bringup
  暴露 `controller` 默认值、`start_sim` 默认 true、`bridge_rate_hz` 默认 500。
- `test_01` 断言 SingleThreadedExecutor 与 controller 接口顺序；`test_02..10` 按名称验证
  姿态/腿行为，不依赖 `/joint_states.name` 数组顺序。

## 集成测试（`test_mujoco_e2e.py` / `test_keyboard_teleop.py`，12 项）

`harness.py` 用 `scripts/run_mujoco.sh` 启动仿真器，再用
`scripts/run_control.sh use_rviz:=false start_sim:=false` 启动控制栈，验证用户实际使用的同一套
二进制与 `env.sh` 环境（`ldd` 检查 `libmujoco.so.4.2.0` 来自 Conan）。

- **启动/版本**：`MuJoCo version 4.2.0`、`ldd` 无 `/usr/local` 旧库、`UnitreeSystem` active、
  三控制器 active、无 RViz、话题 >20 Hz、初始 PASSIVE。
- **模式**：`/control_input` 发 FSM 命令，等待 `unitree_guide_controller` 日志
  `Switched from ... to ...`；对照 `/joint_states` 12 关节姿态/速度、IMU rpy、odometry 位移与
  高度。每次开始前 `ensure_fixed_stand()`，结束后回 FIXEDSTAND。
- **TROT 方向**：记录 `rt/sportmodestate` 位姿/IMU yaw 作参考，TROTTING 下发标准 body twist
  `vx=±0.25`（3 s）、`vy=±0.35`（1.8 s，+左）、`rz=±0.45`（1.2 s，+逆时针），检查位移
  （初始 body frame）、yaw 响应
  符号、平均关节速度、高度/倾角；随后 `command=2` 回 FIXEDSTAND。
- **安全包络**：`rz` 需 >~0.4 才越过步态转向死区；长时/高速转向和侧移偶发失稳，所以测试用
  已验证包络。**六个 trot 方向测试各自 `stack.restart()`**（全新仿真 + 控制器），日志为
  `control_runN.log` / `mujoco_runN.log`。这不证明任意输入/连续运动稳定（见 `../todo.md`）。
- **v0.0.8 统一输入后的集成回归（2026-12-27）**：`test_mujoco_e2e.py` 11/11（guide 前进/后退/
  侧移×2/转向×2 + FreeStand/SwingTest/BalanceTest + 启动/固定站）与
  `test_keyboard_teleop.py` 1/1 均通过；此时 `/control_input` 已是 Header+command+标准
  body Twist（vx/vy/vz/rz），旧 lx/ly/rx 映射已删除。rqt GUI 点击未重测（其发布字段由上述静态
  契约检查）；OCS2 未运行（optional 未验收模块）。
- **RL 当前端到端**不在 pytest 内：由 `scripts/run_rl_pipeline_probe.sh`（Action 流程，500/50 Hz）
  与 `docs/validation/v0.0.6/` 记录；随机摔倒演示由 `scripts/run_random_pose_demo.sh`；
  Webots R2025a 的 smoke（v0.0.9：StandUp + `vx` 前进/停止）由 `scripts/run_webots_smoke.sh` 手工验证（非 pytest）。

## C++ 单元测试（gtest，不在 pytest 内）

```bash
source scripts/env.sh
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
colcon test-result --verbose
```

- `libraries/rl_inference/test/`：factory（未知/禁用后端、available）、TorchScript（himloco 与
  Torch 对比）、ONNX Runtime、MNN；4 套件（20 cases）。
- `test_observation_pipeline.cpp`：100 帧 ring 容量/覆盖/latest-wins、ProprioceptiveObservation
  元数据、ObservationHistory `{5..0}` 新旧顺序、term-major getup 5 步历史布局；6 cases。
- `test_model_manager.cpp`：walk_natural 清单/默认映射（225 维 term-major、per-leg joint order、kp25/kd0.5）、旋转 `joint_order` 下 action clip/hip-scale/
  target/kp/kd 与 dof 映射、`lin_vel` 拒绝、robot_lab FR/FL/RR/RL 顺序与默认姿态、eager 槽位
  加载/按槽绑定、per-slot 后端 override（torch/onnx/mnn 目录解析）、stand_up 类型分组
  joint_order/默认姿态/term 历史/EMA/自动交接配置、**4-DOF 配置驱动关节数与
  `num_of_dofs` 不匹配拒绝**；8 cases。
- `test_policy_state.cpp`：`PolicyTransition` 的 RL/DOWN command→FSM 映射、`STAND_UP` 只作 RL
  内部 phase（不产生 FIXEDSTAND target）；`NoFixedStandTarget` 遍历三 transition × command 0–5；
  **4 cases**。
- 合计 **7 个 gtest 套件 / 38 cases**（rl_inference 4/20、observation 1/6、model_manager 1/8、
  policy_state 1/4）；colcon test-result 汇总 **45 tests**。

## AS2-W 轮臂独立实验

[轮臂检查](../controllers/ocs2_wheel_arm_controller/README.md#复测)单独构建和执行。
包含控制器与 MuJoCo 的 gtest、验收程序的反例、ROS 2 和 Qt 操作测试，以及两套引擎的
[开门实验](../docs/rsi/wheel_arm.md)。不计入上面的默认套件。

## Webots 适配的静态契约

`test_plugin_descriptions` 还检查 `webots_quadruped_hardware/WebotsGo2System` pluginlib 声明
（base `webots_ros2_control::Ros2ControlSystemInterface`）、`robot.xacro WEBOTS:=true` 展开后的
`<ros2_control>`/`<webots>`、12 关节 command/state 接口名、`imu_sensor` 与 **`odometer`**
（6 个 GPS state interface，与 MuJoCo 同名），并断言 **`Go2.proto.template` 的 `Physics` 在顶层
Robot 上（不再有 `DEF trunk Solid` 外壳）**、GPS/IMU 设备在物理 Robot 下、launch 的 spawner
超时与 `odometer_log`、smoke 的 `vx` 行走检查存在——防止再次出现“base 被钉住/只动腿”的回归。
Webots **运行** smoke（R2025a headless + 3 controllers + StandUp Action + `vx=0.5` 前进/停止 +
PS5 L2+X 状态切换）不在 pytest 内，由 `scripts/run_webots_smoke.sh` / 手工脚本运行（非 CI 门禁）；
步骤和结果见 [../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md) §6。

## G1 适配的静态契约

`test_g1_passive_description_contract` 检查 G1 29-DoF 的 `xacro/robot.xacro`（含
`xacro/ros2_control.xacro`）：`G1System`、`HardwareUnitreeG1` plugin、29 个 revolute joint 与
command/state/IMU 接口；`robot_control.yaml` 的 `passive_only: true`、`joints`、无
`policy_models`/`stand_pos`/`down_pos`；以及 controller_manager/broadcaster 配置。
`test_plugin_descriptions` 同时验证 `HardwareUnitree` 与 `HardwareUnitreeG1` 两个 pluginlib 类。
G1 **运行** smoke（MuJoCo `-r g1` + eth4 → 3 controllers → passive）不在 pytest 内，步骤与结果见
[../descriptions/unitree/g1_description/README.md](../descriptions/unitree/g1_description/README.md)。

## 产物与限制

- 运行产物：`build/test_v003/{mujoco,control}.log`、`*_runN.log`、`measurements.jsonl`、
  `keyboard.typescript`、`sportmode_probe_build/`；`verify_mujoco_sim.sh` 写
  `build/verify_v003/`。原始 pytest/verify/control/mujoco 日志不入库（`.gitignore` 已忽略）。
- 仅 Linux x86_64 + WSL2/WSLg；没有 CI/无头 Xvfb 方案；集成测试独占 Unitree domain 1，不能
  与手工仿真/另一个测试并发；ROS domain 43 与 smoke 的 42 隔离。
- 只测 Go2 默认场景与中等/安全输入；无长时间耐久、故障注入；C++ 单元测试覆盖队列/历史/
  推理后端/model manager/policy transition，底层控制器仍主要靠 E2E。
- RL 策略质量/长时稳定性未验收；walk_natural（ONNX 约 0.22 m/s @ 0.5 命令）与 himloco 的 ONNX/MNN 已转换并做数值等价 + probe，其它策略
  未转换；单命令 OCS2 未实跑；详见 `../todo.md`。
- `test_01` 的 `ldd`/构建路径检查假设默认 `~/quadruped_deps` 且用 Conan 流程。
- 当前版本（v0.0.6）本轮跑了静态 17 + colcon 44 + 定向 RL probe/rqt/随机演示；**全量 29 项
  guide pytest 未重跑**。

## Executor / CPU 基准（不在 pytest 内）

- 默认 `control_executor=single`（仓库内 `quadruped_control_node`）；`test_01` 断言日志含
  `Controller manager executor: single (SingleThreadedExecutor)`。
- controller_manager/guide/RL 频率统一 500 Hz；CPU A/B 尚需在 500 Hz 重跑（见 `../todo.md`）。
- 对比：`bash scripts/run_executor_cpu_benchmark.sh --runs 3`（6 trials，约 4 分钟；
  ROS domain 44），日志 `build/executor_cpu/`。
- 运行中任意时刻可 `python3 scripts/cpu_monitor.py --duration 30` 获取 1 行/秒 CPU。
