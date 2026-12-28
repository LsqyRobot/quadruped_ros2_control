# 构建、测试与验证

> 本文是 build / test / validation 的入口与当前结果摘要。测试内部细节见
> [tests/README.md](../tests/README.md)；本轮完整实测见
> [validation/v0.0.6/README.md](validation/v0.0.6/README.md)；Conan 细节见
> [conan/README.md](../conan/README.md)。

## 1. 构建

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
bash scripts/build.sh        # 12 个 ROS2 包（含 rqt、webots_quadruped_hardware 与 g1_description）
```

- 首次环境（apt、Conan、unitree_mujoco、补丁）由 `scripts/setup_env.sh` 负责；
  `scripts/build.sh` 用 Conan toolchain + `--symlink-install` 构建 12 包（v0.0.6 验证时 10 包，
  v0.0.7 新增 `webots_quadruped_hardware`，v0.0.8 新增 `g1_description`）。
- 直接对仓库根 `colcon build` 会因 OCS2 等可选依赖缺失而失败；请用 `build.sh`。
- 干净重建：清 `build/ install/ log/` 后重跑 `setup_env.sh` → `build.sh`；先看
  [troubleshooting.md](troubleshooting.md)。

## 2. 测试命令

```bash
source scripts/env.sh

# 快速静态/契约（约 2 s，17 项；不需要仿真）
bash scripts/run_tests.sh -m "not integration"

# 完整 pytest（29 项：17 静态 + 12 MuJoCo 集成；需要 WSLg；约 4–5 分钟）
bash scripts/run_tests.sh

# C++ gtest（rl_inference + rl_quadruped_controller）
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
colcon test-result --verbose

# RL 端到端 probe（domain 43；产物 build/rl_pipeline_probe/）
bash scripts/run_rl_pipeline_probe.sh

# 随机摔倒 → StandUp Action 演示（domain 55；WSLg + xdotool）
bash scripts/run_random_pose_demo.sh

# Webots R2025a 仿真（v0.0.7 基础适配；见 §5、docs/quickstart.md §8）
bash scripts/run_webots_smoke.sh                       # 自动 headless smoke（build/webots_smoke/）
ros2 launch webots_quadruped_hardware webots.launch.py gui:=false   # 交互式启动

# guide smoke 验收（20 项；domain 42）
bash scripts/verify_mujoco_sim.sh

# Conan 最小消费者 / 运行时验证
bash scripts/conan_verify.sh

# single/multi executor CPU 对比（6 trials，约 4 分钟；domain 44）
bash scripts/run_executor_cpu_benchmark.sh --runs 3

# 运行中看 1 行/秒 CPU
python3 scripts/cpu_monitor.py --duration 30
```

- `run_tests.sh` 会 source `env.sh` 并设 `ROS_DOMAIN_ID=43`
  （`QUADRUPED_TEST_ROS_DOMAIN_ID` 可覆盖）；`verify_mujoco_sim.sh` 用 42；
  `run_rl_pipeline_probe.sh`/`run_random_pose_demo.sh` 分别用 43/55。
- 集成测试与 smoke 都会自启停 `unitree_mujoco`；**不要并发跑**（Unitree domain 1 +
  `lo` 单实例）。运行前确认没有残留 `unitree_mujoco`/`ros2_control_node`。
- 测试套件结构与每项断言、gtest 分类见 [tests/README.md](../tests/README.md)。

## 3. 当前版本（v0.0.6）验证摘要

- **Build**：10 packages 成功（`scripts/build.sh`）。
- **colcon**：44 tests / 0 failures；gtest **37 cases**（model_manager 7、observation 6、
  policy_state 4、rl_inference 20）。
- **静态 pytest**：17 passed。覆盖 Go2 xacro/interface/plugin、MuJoCo 4.2.0 patch/版本、
  RL 观测/模型槽位/参数，以及 3 状态 FSM + StandUp Action + rqt 契约。
- **默认 probe**（v0.0.6 基线，ONNX，`rl=himloco, stand=stand_up`；v0.0.8 起 `rl=walk_natural`，见 §3.4）：`passive → fixed down →
  StandUp Action → RL stand_up → RL locomotion`；500 Hz updates / 50 Hz inference / 300 次
  推理；stand_up→locomotion 实测 1.80 s。
- **Action 实测**：from FIXEDDOWN（1.8 s）、from PASSIVE（安全路线约 3.7 s）、
  from RL locomotion（先阻尼 0.6 s）、cancel（回 PASSIVE）均通过；强制阈值 −1.5 的摔倒
  恢复循环通过；rqt 点击 StandUp 成功。
- **随机摔倒演示**：3/3 公开姿态成功（2.41 s each；gz −0.99~−1.00；err 0.082–0.103 rad；
  2.2 s 无复倒）；8 个补充 keyframe 样本也成功（11/11）；默认门限未放宽。
- **全量 29 项 pytest（guide 集成）在本轮 v0.0.6 未重跑**；改 guide/common 代码时必须跑。
  完整过程、门限、Action/rqt/随机演示表格见
  [validation/v0.0.6/README.md](validation/v0.0.6/README.md)。

## 3.1 v0.0.7 追加：Webots 适配 smoke

- **Build**：11 packages（新增 `webots_quadruped_hardware`；v0.0.6 的 10 包验证见上）。
- **静态 contract**：17 passed，其中 `test_plugin_descriptions` 增加了 `WebotsGo2System`
  pluginlib、`WEBOTS=true` xacro（joint/IMU 接口名与 MuJoCo 路径一致、`<webots>` 插件）断言。
- **Webots R2025a headless smoke**（`ros2 launch webots_quadruped_hardware webots.launch.py gui:=false`）：
  `WebotsGo2System` 12 joints + imu=yes；`joint_state_broadcaster`/`imu_sensor_broadcaster`/
  `rl_quadruped_controller` active；PASSIVE 调 StandUp Action → `success=true`、`projected_gravity_z=-1.0`、
  `joint_error≈0.174 rad`、`rl_phase=locomotion`；stand_up updates≈422 Hz、inference 50 Hz；
  Webots launch 日志无 WARNING/ERROR。
- 自动 smoke 脚本：`bash scripts/run_webots_smoke.sh`（启动 → 等 Action server → 发 Action →
  检查 `SUCCEEDED` → 清理；本次复跑通过；日志 `build/webots_smoke/`）。
- 只验证了 RL stand-up 这一步；guide、速度指令、fall recovery、随机摔倒演示、GUI、长期稳定性
  未验证。限制/参数见 [webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md) 与
  [todo.md](../todo.md) §8。

## 3.2 v0.0.7 追加：动态关节数（配置驱动）

- 去掉 `kProprioceptiveJointCount` / `kPolicyJointCount` 与 12 元素固定数组；`joints`
  （`robot_control.yaml`）是关节数唯一来源，manifest `num_of_dofs` 必须等于 `joints.size()`；
  观测/动作/命令/共享 `StateFixedDown`/`BaseFixedStand` 动态分配。
- 新增 `test_model_manager` 的 4-DOF 合成 manifest 测试 + `num_of_dofs` 不匹配拒绝；
  **gtest 38 cases / colcon 45 tests**（model_manager 8、observation 6、policy_state 4、
  rl_inference 20）；静态 17 passed；Go2 12-DOF MuJoCo probe 与 Webots smoke 复跑通过。
- 未验证：本轮没有非 12-DOF 的真实机器人端到端运行（只有 4-DOF manifest/映射单测）；轮足/
  人形/手指的 action/observation 语义、硬件插件与状态机 profile 化仍是开放项（todo §4/§5）。

## 3.3 v0.0.8 追加：G1 29-DoF 人形 passive-only

- 新增 `descriptions/unitree/g1_description`（官方 unitree_ros 29-DoF URDF/35 mesh 子集
  + ros2_control + 配置）、`hardware_unitree_sdk2/HardwareUnitreeG1`（`unitree_hg` LowCmd/
  LowState，29 关节 + IMU）、RL 控制器 `passive_only: true`（无策略、仅 PASSIVE，忽略
  `/control_input` 与 StandUp）与 `scripts/run_g1_passive.sh`；Build **12 packages**。
- 静态 pytest **20 passed**（新增 `test_g1_passive_description_contract` + plugin 双类检查；v0.0.8 后续加 `test_unified_control_input_contract`、`test_ps5_control_contract`）；
  gtest 仍为 45 tests / 38 cases（未改 RL 观测/推理代码）；静态无 G1 运行态单测。
- G1 passive smoke（MuJoCo `-r g1` + `eth4`，2026-12-27）：3 控制器 active、
  `fsm_state=passive`、`/joint_states` 29 个关节有非零位置、IMU 四元数/角速度/加速度有效；
  PASSIVE 下逐步倒地（预期）；详见 [../descriptions/unitree/g1_description/README.md](../descriptions/unitree/g1_description/README.md)。
- 关键环境坑：`unitree_hg::LowState_` 2092 B 在 WSL `lo` 上跨进程收不到（Go2 1180 B 正常）；
  `run_g1_passive.sh` 自动用 default-route 接口（本机 `eth4`）并同时配置 simulator/hardware。
  **未验证**：G1 策略/站立/行走、23-DoF/带手、Webots G1、真机。

## 3.4 v0.0.8 追加：Go2 主运动模型 walk_natural（替换 himloco）

- 训练：用户自训 IsaacLab 3.1.0 `Go2-Walk-Natural-Proprio`；原始最终 checkpoint
  `go2_walk_natural_final.pt` 是 RSL-RL 训练检查点（不是部署格式），部署用 `exported/policy.pt`
  （TorchScript）→ `walk_natural.onnx`（opset 17，`observations [1,225]` → `actions [1,12]`）。
  资产在 `descriptions/unitree/go2_description/config/{onnx,pytorch}/walk_natural/`；
  `robot_control.yaml` 的 `policy_models.rl.folder` 由 `himloco` 改为 `walk_natural`。
- 训练契约：5×45 纯本体历史，`history_order: term`，顺序 `[ang_vel, gravity_vec, commands,
  dof_pos, dof_vel, actions]`；`action_scale=0.25`、kp=25/kd=0.5、无 clip/EMA、原始命令
  （scale 1.0）；**joint_order 是 per-leg FL,FR,RL,RR**（Newton 默认；训练日志
  `Resolved joint names ... JointPositionAction`），不要照抄 stand_up 的 type-major。
- 验证（2026-12-27，MuJoCo，**旧权重**；2026-12-29 已替换为 v13，旧文件不保留）：
  3 控制器 active；stand_up 稳定（gz=-1.000、err=0.093 rad）→ Action success → RL locomotion；
  500 Hz / 50 Hz / 300 次推理；前进 **vx=0.5 m/s、6 s** 时 `rt/sportmodestate` base x
  -0.03 → +1.29 m（约 0.22 m/s），z 0.385–0.394 m，无跌倒/无 inference error。
  `vx=0.15` 时几乎不动（~1 cm/6 s），probe 前进命令由 0.15 改为 0.5。
- **2026-12-29 v13 复测**：`walk_natural_final.pt` iter 11743 的 actor 与 `exported/policy.pt`
  完全一致；ONNX vs TorchScript max diff 3.05e-5；MuJoCo `vx=0.5` 6 s body_x **2.018 m**
  （~0.336 m/s）、无跌倒；**Webots smoke 8 s PASS**（默认 sim time，body_x 1.523 m）。
  详见
  [walk_natural README](../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)。
- **2026-12-29 v0.0.10 时间源**：launch `use_sim_time`——Webots 默认 `true`（运行时 world 追加
  `Ros2Supervisor`，`ros2_supervisor.py` 发布 `/clock`，`/Ros2Supervisor/clock`→`/clock`），
  MuJoCo 默认 `false`（墙钟）。`PolicyState` 50 Hz 采样改由 500 Hz controller 时间戳驱动
  （去 sampler 线程，仅 inference worker），StandUp feedback 用 `rclcpp::Time`。复测：
  Webots sim `Time source: simulation`、stats 500/50/50 Hz（sim）、smoke 1.523 m；wall 回退
  `Time source: wall`、updates≈382–413 Hz wall、sampled/inference≈50 Hz、1.598 m；MuJoCo wall
  `Time source: wall`、stats 500/50/50 Hz（wall）、6 s 1.999 m（此前 2.018 m）；PS5 L2+X 全流程
  在 sim time 下 PASS；静态 20、colcon 45 tests。`mode:=fast`、fall recovery/cancel、guide 在
  sim time 下未复测。详见 [validation/v0.0.10](validation/v0.0.10/README.md)。
- 测试：静态 20 passed、gtest 45 tests / 38 cases（`LoadsWalkNaturalDefaults` 覆盖新 manifest；
  `LoadsHimlocoWithEveryCompiledBackend` 仍保留 himloco 作 legacy 后端测试）。
- 未验收：真机、Webots、长时稳定性、横向/转向闭环（本轮只测前向 0.5）；`himloco` 资产未删除，
  保留作 legacy/fallback。详见
  [../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md](../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)。

## 3.5 v0.0.8 追加：统一 `/control_input`（Header + command + body Twist）

- `control_input_msgs/msg/Inputs` 改为 `std_msgs/Header header`（`stamp` + `frame_id="base"`）+
  `uint8 command` + `geometry_msgs/Twist twist`；旧 `lx/ly/rx/ry` 字段与
  `x=ly, y=-lx, yaw=-rx` 映射删除。Twist：`linear.x=vx` 前后（+前进）、`linear.y=vy` 左右
  （+左）、`linear.z=vz` 上（guide debug / OCS2；RL 忽略）、`angular.z=rz` 旋转（+左转/CCW）、
  `angular.x/y` 仅 guide FreeStand roll/pitch。RL `PolicyState` 的 commands 观测直接取
  `[twist.linear.x, twist.linear.y, twist.angular.z]`。
- 迁移：rqt（输入框改为 vx/vy/rz，默认 vx=0.50，发布 header.stamp + Twist）、keyboard/joystick/
  unitree_joystick、rl_pipeline_probe、random_pose_standup_demo、verify_mujoco_sim、tests/harness；
  guide TROTTING/BALANCETEST/FREESTAND/SWINGTEST 与 OCS2 TargetManager 改用标准轴；集成测试
  参数改为 vx/vy/vz/rz（+左/CCW 为正）。
- 验证：静态 **20 passed**（新增 `test_unified_control_input_contract`、`test_ps5_control_contract`）；gtest 45 tests /
  38 cases；`run_rl_pipeline_probe.sh`（`vx=0.5`, 6 s）base x -0.03→+1.29 m、z 0.385–0.394 m、
  无跌倒；guide 集成 11/11 + keyboard 1/1 通过（全量 pytest 32 项分项全部通过）。
- 未做：timestamp 目前只携带/锁存，无 stale timeout/乱序过滤；rqt GUI 本轮未点击；OCS2 未运行。
  详见 [../commands/README.md](../commands/README.md) 与 [todo.md](../todo.md) §11。

## 3.6 v0.0.8 追加：PS5 DualSense 手柄 → Go2 RL

- 检测：Windows 有 DualSense Wireless Controller（USB VID_054C/PID_0CE6，HID gamepad 接口）；
  WSL2 `/dev/input` 为空且无 usbipd，因此新增 Windows 纯 ctypes HID 桥
  `scripts/ps5_bridge_windows.py`（读 DualSense report 0x01，UDP 发到 WSL 的 39876 端口）+
  WSL rclpy 节点 `scripts/tools/ps5_control_node.py`（`scripts/run_ps5_control.sh`）。
  映射：左摇杆 vx/vy、右摇杆 X=rz（标准 body 帧，deadzone 0.25，最大 0.60/0.40/0.60）；
  **L2+Cross(X) 状态相关站立/趴下共用键**（订阅 `fsm_state`/`rl_phase`）：PASSIVE/FIXEDDOWN→
  StandUp Action；RL（stand_up/locomotion）→command2 FIXEDDOWN 趴下，趴下后再按重新起立；
  L2+O=PASSIVE (command1)；L2+Square=FIXEDDOWN (command2)；L2+Triangle=cancel StandUp；UDP 0.35 s
  超时/松杆清零 twist。**一键 `bash scripts/run_ps5_joystick.sh`**（自动起 RL 栈+Windows 桥+node，
  Ctrl+C 清理；flags `--no-stack/--no-bridge/--rviz/--port`），实测启动/清理成功（WSL + Windows
  bridge python 均无残留）。详见 [../docs/joystick/ps5_joystick_contol.md](../docs/joystick/ps5_joystick_contol.md)。
- 验证：Windows HID 打开/空闲读取 + UDP 到 WSL node 实连通过；MuJoCo RL 栈上用同格式 UDP
  合成按键：PASSIVE L2+X → StandUp success → RL locomotion；RL L2+X → FIXEDDOWN；FIXEDDOWN
  L2+X → 再次 StandUp success → RL locomotion；ly=1（vx=0.6）4 s dx≈1.09 m，z≈0.406；L2+O →
  PASSIVE。物理按键 L2+X 未由自动测试实际按压（桥会打印 `buttons=L2,Cross(X)` 供确认）；
  蓝牙/真机/其它按键未测。静态 20 / pytest 32（新增 `test_ps5_control_contract`）。

## 3.7 v0.0.9 追加：Webots 物理接入修复（base 自由）+ 行走/PS5 验证

- **根因**：旧 `Go2.proto` 的 `Physics` 在 `trunk` 子 Solid、顶层 Robot 无 Physics → Webots 把 base
  固定在静态环境（ODE fixed joint）：PASSIVE 不倒地（odometer z 恒 0.350）、`vx` 无位移，但关节会动。
- **修复**：把 `boundingObject`/`physics` 移到顶层 Robot（6.921 kg）；拆掉 `trunk Solid` 外壳，
  IMU/Gyro/Accelerometer/GPS 与 12 关节直接挂在 Robot 下（否则报 “parent Solid has no Physics”）。
  新增 `GPS { name "odometer" }` → `WebotsGo2System` 导出 `odometer`（position/velocity x/y/z），
  xacro 同步；`odometer_log:=true` 可 1 Hz 打印。`imu_link` 改为非物理子节点。
- **验证（旧 walk_natural 权重；2026-12-29 替换为 v13）**：
  `bash scripts/run_webots_smoke.sh`（headless，`odometer_log:=true`）→ PASS：
  PASSIVE 倒地 z≈0.047–0.058；StandUp success，`gravity_z≈−0.999`、`joint_error≈0.09`；
  `vx=0.5` 3 s body-frame 前进 **0.546 m**（IMU yaw 投影 odometer），零指令后仍 `rl/locomotion`；
  无 Webots/ROS warning。PS5 L2+X（Webots，合成 UDP）：PASSIVE→StandUp→RL→FIXEDDOWN→
  StandUp→RL→L2+O→PASSIVE 全通过。`run_ps5_joystick.sh --webots` 启动/清理无残留；
  `gui:=true` 启动（3 controllers active / Action ready）通过；guide controller 可 active（未运动验收）。
- **启动可靠性**：spawner `--controller-manager-timeout 120 --service-call-timeout 60
  --switch-timeout 30`，smoke 等 Action 180 s（曾复现 WSL2 FastDDS 慢发现导致 default 10 s 超时失败）。
- **工具**：`scripts/run_webots.sh`（默认 GUI；`--headless`/`--odometer-log`）、
  `scripts/tools/webots_control_probe.py`、`run_ps5_joystick.sh --webots`（默认 GUI；`--webots-headless` 无窗口）。
- 静态契约（`test_plugin_descriptions` / `test_ps5_control_contract`）加：proto Physics 位于 Robot、
  odometer 接口、launch 超时/odometer_log、smoke/walk probe、PS5 --webots；仍 **20 passed**。
- **未验证**：`vy`/`rz`、摔倒恢复、随机摔倒演示、cancel、`mode:=fast`、长时/不同地面、guide 运动、
  GUI 内逐项操作、与 MuJoCo 数值等价性。详见 [../docs/webots.md](../docs/webots.md) 与
  [../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md) §7。

## 4. 维护约定

- 改 FSM/Action/模型/硬件接口后：先跑静态 20 → 至少 build + 相关 probe/集成；再更新
  [state_machine/README.md](state_machine/README.md)、[../hardwares/README.md](../hardwares/README.md)
  （若接口变化）、验证记录与 [../todo.md](../todo.md)。
- 验证记录只保留当前版本：`docs/validation/v0.0.x/`；旧版本在 git 历史中，不要留在工作树。
- 新增测试/断言时同步 [tests/README.md](../tests/README.md) 与基线计数；当前基线：
  12 packages（v0.0.6 为 10，v0.0.7 新增 Webots，v0.0.8 新增 G1 description）/ 45 colcon /
  38 gtest / 静态 20 / pytest 32 items。
