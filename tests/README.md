# 测试套件（v0.0.6：3 状态 FSM + StandUp Action）

> **历史验证记录**：v0.0.1–v0.0.5 的整个 `docs/validation/` 目录已按用户要求从工作树
> 移除，完整内容在 git 历史 `06b0906` 可取；下文出现的历史 `docs/validation/v0.0.x/`
> 路径是历史引用。当前只保留 [docs/validation/v0.0.6/](../docs/validation/v0.0.6/README.md)。


基于 pytest 的自动回归/功能测试，全部从仓库根目录通过 `scripts/run_tests.sh` 运行。
共 **29 项**：17 项静态/契约 + 12 项 MuJoCo 4.2.0 实机集成（需 WSLg）。
v0.0.3 保持 29 项不变，扩展了静态断言（500 Hz 对齐、RL 观测/推理描述、统一 launch、
rqt 手动控制页契约（文件/plugin.xml 导出/`/rl_quadruped_controller/fsm_state` 发布）、
bridge-rate patch），并新增 C++ gtest（见下文「C++ 单元测试」）。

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
`lo` / domain 1。`tests/` 中的测试不修改仓库文件；运行产物写到 `build/test_v003/`。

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

`tests/harness.py` 自行用 `scripts/run_mujoco.sh` 启动仿真器，再通过
`scripts/run_control.sh use_rviz:=false start_sim:=false` 启动控制栈（避免与
v0.0.3 单命令 launch 的自动仿真器重复）；验证的是用户实际使用的同一套二进制与
`env.sh` 环境（`ldd` 检查 `libmujoco.so.4.2.0` 来自 Conan）。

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

## v0.0.3 的追加断言（仍在上述 29 项内）

- `test_controller_manager_configuration`：`controller_manager.update_rate == 500`；
  RL 包无 `src/*.h|*.hpp`（头文件都在 `include/rl_quadruped_controller/`，含 `RlQuadrupedController.h`）；
  RL 描述默认 `observation_rate_hz == 500.0`、`inference_rate_hz == 50.0`、
  `observation_queue_size == 100`、`inference_backend == "onnx"`（v0.0.5 默认 ONNX）、`inference_model == ""`，且 `config/{onnx,pytorch,mnn}` 布局完整、himloco/legged_gym/robot_lab/stand_up 在 onnx/pytorch 目录均有资产；
  v0.0.4 追加：`policy_models.rl.folder == "himloco"`、`policy_models.stand.folder == "stand_up"`、模型 config 的 `joint_order`
  是 `joints` 的排列、`PolicyModelConfig.h`/`RLModelManager.h`/`PolicyState.h`/
  `PolicyTransition.h` 存在、旧 `Estimator.h` 已不存在；stand_up manifest 额外断言
  `controller_joint_order == joints`、训练侧按类型分组 joint_order、42 维/term 历史、
  action_scale=0.5、EMA 0.6、auto_stand_to_rl=true；`fall_recovery` 默认 enabled=true、
  gravity_z_threshold=-0.5、hold_seconds=0.4、damping_seconds=0.6；并校验
  `commands/rqt_rl_fsm_control` 的文件、plugin.xml 类导出、`scripts/run_rqt_control.sh`
  以及控制器源码中的 `/rl_quadruped_controller/fsm_state` 状态发布 topic。
  **v0.0.6 追加**：控制器源码不含 `FSMStateName::FIXEDSTAND`、RL 包无 `StateFixedStand.{h,cpp}`
  且含 `StateRL.cpp`、`/rl_quadruped_controller/stand_up` action server 与
  `/rl_quadruped_controller/rl_phase` 发布；`control_input_msgs/action/StandUp.action` 存在
  且 CMakeLists 引用；rqt 页使用 `control_input_msgs.action.StandUp` + `ActionClient`，
  订阅 `rl_phase`。`fall_recovery` 默认值仍 enabled=true / -0.5 / 0.4 / 0.6。
- `test_unitree_mujoco_go2_config`：external `simulate/config.yaml` 的
  `bridge_rate_hz == 500`，且等于 controller_manager.update_rate。
- `test_unitree_mujoco_4_2_0_patch_is_applied`：同时验证 v0.0.3 bridge-rate patch
  已干净应用。
- `test_launch_arguments_default_to_rviz_and_go2`：guide/RL wrapper 的共享 bringup
  暴露 `controller` 默认值、`start_sim` 默认 true、`bridge_rate_hz` 默认 500。
- `test_01` 仍断言 SingleThreadedExecutor 与 controller 接口顺序；`test_02..10`
  按名称验证姿态/腿行为，不依赖 `/joint_states.name` 数组顺序。

## C++ 单元测试（v0.0.3–v0.0.4，不在 pytest 内）

```bash
source scripts/env.sh
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
colcon test-result --verbose
```

- `libraries/rl_inference/test/`：factory（未知/禁用后端、available 列表）、TorchScript
  （himloco 与直接 Torch 对比）、ONNX Runtime、MNN；4 个 gtest 套件（20 cases）。
- `controllers/rl_quadruped_controller/test/test_observation_pipeline.cpp`：100 帧 ring
  容量/覆盖/latest-wins、ProprioceptiveObservation 元数据、ObservationHistory
  新旧顺序（标准 `{5..0}` 为 newest→oldest，与旧 Torch buffer 一致）、v0.0.5 term-major
  getup 5 步历史布局；6 cases。
- `controllers/rl_quadruped_controller/test/test_model_manager.cpp`（v0.0.4/0.0.5）：himloco 清单/
  默认映射、旋转 `joint_order` 下的 action clip/hip-scale/target/kp/kd 与 dof 映射、
  `lin_vel` 拒绝、robot_lab 的 FR/FL/RR/RL 顺序与默认姿态、eager 槽位加载/按槽绑定、
  robot_control per-slot 后端 override（全部已编译 torch/onnx/mnn；torch 从 config/pytorch/、onnx 从 config/onnx/、mnn 从 config/mnn/ 解析）、getup stand_up 的类型分组
  joint_order/默认姿态/term 历史/EMA/自动交接配置；7 cases。
- `controllers/rl_quadruped_controller/test/test_policy_state.cpp`：`PolicyTransition`
  的 RL/DOWN command→FSM 映射、`STAND_UP` 只作 RL 内部 phase（不产生 FIXEDSTAND target）；
  `NoFixedStandTarget` 遍历三 transition × command 0–5 断言无 FIXEDSTAND 目标；**4 cases**。
- RL 端到端采样/推理（500/50/50 Hz）由 RL pipeline probe 与日志验证（v0.0.6 起 probe 通过
  StandUp Action 调用站立并等待自动 locomotion phase；见 `docs/validation/v0.0.6/`），
  尚未并入 pytest 自动门禁；当前共 7 个 gtest 套件、**37 cases**
  （rl_inference 4/20、observation 1/6、model_manager 1/7、policy_state 1/4）；
  colcon test-result 汇总 44 tests。

## 产物与证据

`build/test_v003/`（每次运行开始清空重建）：

- `mujoco.log` / `control.log`（首个会话）、`*_runN.log`（重启后的会话）
- `measurements.jsonl`：每次 trot 方向的位移/漂移/yaw/roll/pitch/qdot/gyro
- `keyboard.typescript`：PTY 会话输出
- `sportmode_probe_build/probe_build.log`：只读里程计探针的构建日志
- `../verify_v003/`：保留的 20 项 smoke 验收（`verify_mujoco_sim.sh`）输出
- 归档（仅摘要）：`docs/validation/v0.0.3/` 的 README、`measurements.jsonl`、`verify_summary.json`、
  `rl_pipeline/stats.txt` 等；v0.0.2 的历史摘要/README 在 `docs/validation/v0.0.2/`。
- 原始 `pytest.log`、`verify_mujoco_sim.log`、`control*.log`、`mujoco*.log` 等生成物自 v0.0.4 起
  不入库（`.gitignore` 已忽略），运行时写入 `build/`。

## 已知限制

- 仅 Linux x86_64 + WSL2/WSLg（需要 `DISPLAY`）；没有 CI/无头 Xvfb 方案。
- 集成测试独占 Unitree domain 1，不能与手工仿真/另一个测试并发；ROS domain 43
  与 smoke 的 42 隔离。
- 只测 Go2 默认场景与中等/安全输入；无长时间耐久、故障注入；C++ 单元测试仅覆盖 v0.0.3 新增的队列/历史和推理后端，底层控制器仍主要靠 E2E。
- RL 策略质量/长时稳定性未验收；himloco 的 ONNX/MNN 已转换并做数值等价 + RL probe，其它策略未转换；单命令 OCS2 未实跑（缺 OCS2 依赖）；详见 `docs/validation/v0.0.3/README.md` 与 `../todo.md` §0。
- `test_01` 的 `ldd`/构建路径检查假设默认 `~/quadruped_deps` 且用 Conan 流程；
  旧 `/opt` 回退环境不属于 v0.0.2 的验收范围。

## Executor / CPU 基准（不在 pytest 内）

- 默认 `control_executor=single`（仓库内 `quadruped_control_node`）；pytest `test_01`
  断言日志含 `Controller manager executor: single (SingleThreadedExecutor)`。
- v0.0.3 将 controller_manager/guide/RL 频率统一到 500 Hz；v0.0.2 的 CPU A/B 数据是
  1000 Hz 下测的，尚未在 500 Hz 重跑（见 `../todo.md` §0）。
- 对比基准：`bash scripts/run_executor_cpu_benchmark.sh --runs 3`（6 trials，约 4 分钟；
  ROS domain 44），日志 `build/executor_cpu/`，方法/结果见
  `../docs/validation/v0.0.2/executor_cpu_comparison.md`（历史 1000 Hz 基线）。
- 运行中任意时刻可 `python3 scripts/cpu_monitor.py --duration 30` 获取 1 行/秒 CPU；
  它不属于 pytest，不会改变测试的 CPU 时序。
