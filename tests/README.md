# v0.0.2 测试套件

基于 pytest 的自动回归/功能测试，全部从仓库根目录通过 `scripts/run_tests.sh` 运行。
共 **29 项**：17 项静态/契约 + 12 项 MuJoCo 4.2.0 实机集成（需 WSLg）。

默认关节/腿顺序是 **FL, FR, RL, RR**（`JOINT_ORDER`）。静态测试断言 xacro、
`ros2_control` 接口、guide `joints`/`down_pos`/`feet_names` 与 `foot_force` 顺序；
`test_01` 还断言 controller 实际收到的 `Joint state interface order` /
`Joint command interface order` 日志严格为该顺序。注意：官方
`joint_state_broadcaster` 用 `unordered_map` 生成 `/joint_states.name`，该话题的
name 数组顺序不保证（值按 name 正确）；不要用话题数组顺序做断言。

```bash
cd ~/quadruped_ros2_control
bash scripts/run_tests.sh                       # 全部（约 4–5 分钟）
bash scripts/run_tests.sh -m "not integration"  # 仅静态/契约（约 1 秒）
bash scripts/run_tests.sh -k "test_09 or test_08" -vv
```

前置：已执行 `setup_env.sh` / `build.sh`；`DISPLAY` 可用；没有其它
`unitree_mujoco` 在运行。`run_tests.sh` 会 `source scripts/env.sh` 并把 ROS domain
设为 **43**（可用 `QUADRUPED_TEST_ROS_DOMAIN_ID` 覆盖）；Unitree DDS 仍固定
`lo` / domain 1。`tests/` 中的测试不修改仓库文件；运行产物写到 `build/test_v002/`。

## 文件

| 文件 | 作用 |
|---|---|
| `conftest.py` | 会话级 `stack` fixture：一次性启动/停止 MuJoCo 4.2.0 + 控制栈；失败时清理 |
| `harness.py` | `MujocoStack`：启停、可选 `control_executor=single|multi`（默认 single）、`/control_input` 发布、`/joint_states`/IMU 采样、FSM 日志解析、`rt/sportmodestate` 只读探针、安全复位/重启；`control.log`/measurements 记录 |
| `test_static_config.py` | 17 项：xacro/URDF 关节与链接（默认 FL, FR, RL, RR）、hardware 接口/传感器（含 foot_force 顺序）、controller_manager 与 FSM 控制器参数契约（joints/down_pos/feet_names 顺序）、IMU broadcaster、plugin XML、launch 参数（`use_rviz`、`control_executor` 默认 single / `CONTROL_EXECUTOR=multi`）、MuJoCo 4.2.0 运行时版本、外部 Go2 配置、4.2.0 patch 已应用 |
| `test_mujoco_e2e.py` | 9 个测试函数（11 个收集项）：PASSIVE→FIXEDDOWN→FIXEDSTAND、FREE STAND、SWING TEST、BALANCE TEST、TROTTING 前进/后退/侧移×2/转向×2；含启动/版本/接口/话题频率、默认 SingleThreadedExecutor 与 controller 接口顺序（FL, FR, RL, RR）检查 |
| `test_keyboard_teleop.py` | 真实 `keyboard_input` 节点经 `script(1)` 伪终端运行：`2,2,4,W×10,Space,2`，验证 FSM 切换与前进位移 |
| `../pytest.ini` | `testpaths`、Markers（`integration`） |

## 集成测试做了什么

`tests/harness.py` 通过 `scripts/run_mujoco.sh` 与 `scripts/run_control.sh
use_rviz:=false` 启动 v0.0.2 的 Conan/4.2.0 栈；因此测试验证的是实际用户启动的
同一套二进制与 `env.sh` 环境（`ldd` 检查 `libmujoco.so.4.2.0` 来自 Conan）。

- **启动/版本**：模拟器日志 `MuJoCo version 4.2.0`、`ldd` 无 `/usr/local` 旧库、
  `UnitreeSystem` active、三控制器 active、无 RViz、话题 >20 Hz、初始 PASSIVE。
- **模式**：`/control_input` 发送 FSM 命令，等待 `unitree_guide_controller` 日志
  `Switched from ... to ...`；对照 `/joint_states` 的 12 关节姿态/速度、IMU rpy、
  odometry 位移与高度。每次开始前 `ensure_fixed_stand()`，结束后回 FIXEDSTAND。
- **TROT 方向**：先记录 `rt/sportmodestate` 的基座位姿/IMU yaw 作参考，在 TROTTING
  下发送 `ly=±0.25`（3 s）、`lx=±0.35`（1.8 s）、`rx=±0.45`（1.2 s），检查基座位移
  （转到初始 body frame）、yaw 响应符号、平均关节速度、高度/倾角；随后 `command=2`
  回 FIXEDSTAND。
- **安全输入包络**：`rx` 必须 >~0.4 才越过步态转向死区；长时/高速转向和侧移在
  v0.0.1 步态上偶发失稳，所以测试使用已验证包络。**六个 trot 方向测试各自
  `stack.restart()`**（全新仿真 + 控制器），日志为 `control_runN.log` / `mujoco_runN.log`。
  这不是“任意输入/连续运动稳定”的证明；限制见 `../todo.md` §1。

## 产物与证据

`build/test_v002/`（每次运行开始清空重建）：

- `mujoco.log` / `control.log`（首个会话）、`*_runN.log`（重启后的会话）
- `measurements.jsonl`：每次 trot 方向的位移/漂移/yaw/roll/pitch/qdot/gyro
- `keyboard.typescript`：PTY 会话输出
- `sportmode_probe_build/probe_build.log`：只读里程计探针的构建日志
- `../verify_v002/`：保留的 20 项 smoke 验收（`verify_mujoco_sim.sh`）输出
- 归档：`docs/validation/v0.0.2/pytest.log`、`measurements.jsonl`、`verify_mujoco_sim.log`

## 已知限制

- 仅 Linux x86_64 + WSL2/WSLg（需要 `DISPLAY`）；没有 CI/无头 Xvfb 方案。
- 集成测试独占 Unitree domain 1，不能与手工仿真/另一个测试并发；ROS domain 43
  与 smoke 的 42 隔离。
- 只测 Go2 默认场景与中等/安全输入；无长时间耐久、故障注入与 C++ 单元测试。
- `test_01` 的 `ldd`/构建路径检查假设默认 `~/quadruped_deps` 且用 Conan 流程；
  旧 `/opt` 回退环境不属于 v0.0.2 的验收范围。

## Executor / CPU 基准（不在 pytest 内）

- 默认 `control_executor=single`（仓库内 `quadruped_control_node`）；pytest `test_01`
  断言日志含 `Controller manager executor: single (SingleThreadedExecutor)`。
- 对比基准：`bash scripts/run_executor_cpu_benchmark.sh --runs 3`（6 trials，约 4 分钟；
  ROS domain 44），日志 `build/executor_cpu/`，方法/结果见
  `../docs/validation/v0.0.2/executor_cpu_comparison.md`。
- 运行中任意时刻可 `python3 scripts/cpu_monitor.py --duration 30` 获取 1 行/秒 CPU；
  它不属于 pytest，不会改变测试的 CPU 时序。
