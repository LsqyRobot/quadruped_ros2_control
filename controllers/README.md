# 控制器索引（controllers）

本目录是 `ros2_control` 的 controller 插件。所有控制器都从 `controller_manager` 加载，
通过 state / command interface 访问硬件（**不是通过 ROS 话题**）；硬件的加载方式、接口合同
与 MuJoCo/真机兼容见 [../hardwares/README.md](../hardwares/README.md)。

**Webots R2025a（v0.0.7 基础适配）** 复用同一批控制器：`webots_quadruped_hardware/WebotsGo2System`
提供与 `HardwareUnitree` 同名的 joint/IMU 接口，`webots_ros2_control` 在 Webots driver 进程内
加载 controller_manager。目前只对 `rl_quadruped_controller` 做了 PASSIVE→StandUp→RL locomotion
smoke；`unitree_guide_controller` 尚未在 Webots 验证，详见
[../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md)。

## 1. 当前有哪些控制器

| 目录 / 插件 | 状态 | 说明 | 文档 |
|---|---|---|---|
| `rl_quadruped_controller`<br>`rl_quadruped_controller/LeggedGymController` | ✅ 当前重点、已验证（MuJoCo） | 3 状态 FSM（`PASSIVE/FIXEDDOWN/RL`）+ RL 内部 `stand_up → locomotion` + StandUp Action + 自动摔倒恢复；模型槽 `rl=walk_natural`（v0.0.8 自训）、`stand=stand_up`；500 Hz 更新 / 50 Hz 推理 | [README](rl_quadruped_controller/README.md) · [状态机](../docs/state_machine/README.md) · [验证](../docs/validation/v0.0.6/README.md) |
| `unitree_guide_controller`<br>`unitree_guide_controller/UnitreeGuideController` | ✅ 保留、独立 FSM；Webots 可加载 active（未运动验收） | 基于 unitree_guide 的旧式 guide FSM（`PASSIVE / FIXEDDOWN / FIXEDSTAND / TROTTING` 等）；与 RL FSM **互相独立**；使用键盘/`/control_input`；部分大步/长时输入已知不稳 | [README](unitree_guide_controller/README.md) · [键盘](../commands/keyboard_input/README.md) |
| `ocs2_wheel_arm_controller/DoorController` | 独立仿真实验 | AS2-W 四轮和六轴臂，私有 OCS2 构建、独立 `/wheel_arm` 接口和开门动作。用 `bash scripts/run_wheel_arm.sh --gui` 启动 | [操作与设计](ocs2_wheel_arm_controller/README.md) · [实测](../docs/rsi/wheel_arm.md) |
| `ocs2_industrial_arm_controller` | 独立仿真实验 | 固定基座 UR5 和 ABB IRB 120 的六轴 OCS2 控制。用 `bash scripts/run_industrial_arm.sh` 选择机型和目标 | [操作与设计](ocs2_industrial_arm_controller/README.md) · [实测](../docs/rsi/industrial_arms.md) |
| `ocs2_quadruped_controller` | ⚠️ 可选，未验收 | 原四足 OCS2 仍缺少完整依赖，未构建或运行。轮臂实验不加载它 | [README](ocs2_quadruped_controller/README.md) |
| `leg_pd_controller` | ⚠️ 可选，未验收 | 简单关节 PD，供只有 effort command 的硬件配合位置控制器；当前 MuJoCo 路径未使用 | [README](leg_pd_controller/README.md) |

共享 FSM 基础设施在 [../libraries/controller_common](../libraries/controller_common/)：
`ControllerBase`、`StatePassive`、`StateFixedDown` 等（guide 的 `StateFixedStand` 仍保留）。
`hardware_unitree_sdk2` 的完整接口表在
[../hardwares/README.md](../hardwares/README.md) §2；当前 Go2 的 controller_manager 配置在
[../descriptions/unitree/go2_description/config/robot_control.yaml](../descriptions/unitree/go2_description/config/robot_control.yaml)。

## 2. 控制器怎么启动、怎么拿接口

1. 在 `robot_control.yaml` 的 `controller_manager.ros__parameters` 下声明 controller
   `type` 和参数；`update_rate` 当前为 **500 Hz**。
2. launch 里用 `controller_manager/spawner` 依次加载 `joint_state_broadcaster`、
   `imu_sensor_broadcaster`、目标 controller（顺序见
   [../libraries/quadruped_bringup/launch/mujoco.launch.py](../libraries/quadruped_bringup/launch/mujoco.launch.py)）。
3. controller 的 `command_interface_configuration()` / `state_interface_configuration()`
   返回 `joint_name/interface`、`sensor_name/interface` 列表；`controller_manager` 在 spawn
   时到 `ResourceManager` 里 claim；只有接口存在且未被占用才激活。
4. `update(time, period)` 中通过 loaned interface 读状态、写命令；硬件 `read()` /
   `write()` 由 controller_manager 在同一周期调用（`read → 各 controller update → write`）。
5. `/control_input`（统一 Header + command + body Twist：vx/vy/rz，锁存）、StandUp Action 等是**控制器外部输入**；
   `/joint_states` / IMU 话题是 broadcaster 的输出。控制器不会去订阅这些话题拿反馈。

## 3. RL 与 guide 的边界（最容易混）

- **本仓库同时存在两套 FSM**：
  - `rl_quadruped_controller`：只有 `PASSIVE / FIXEDDOWN / RL`，无 `FIXEDSTAND`；`RL` 内部
    phase `stand_up → locomotion`；进入 RL 用 **StandUp Action** 或摔倒恢复。
  - `unitree_guide_controller`：保留的 guide FSM，仍含 `FIXEDSTAND`、`TROTTING` 等，用
    guide 键盘/`command` 流程。
- 两者的 launch wrapper 都是同一份
  [quadruped_bringup 的 mujoco.launch.py](../libraries/quadruped_bringup/launch/mujoco.launch.py)，
  只是 `controller:=` 不同；**不要同时 spawn 两个控制同一台机器人的 controller**。
- 当前 FSM、command 表、Action 路由、门限以
  [../docs/state_machine/README.md](../docs/state_machine/README.md) 为唯一权威；RL 的
  `command 3` 不使用、FIXEDDOWN `command 2` 不站立。

## 4. 新增一个 controller 时需要做什么

- 继承 `controller_interface::ControllerInterface`（或现有 `ControllerBase`），实现
  `on_init/on_configure/on_activate/on_deactivate/update` 及接口配置；
- `PLUGINLIB_EXPORT_CLASS`，在包内 XML 导出 `controller_interface::ControllerInterface`，
  CMake `pluginlib_export_plugin_description_file(controller_interface ...)`；
- 在 `robot_control.yaml` 声明 `type`（及参数）；在 launch/脚本里用 spawner 加载；
- 接口名与 `hardware_unitree_sdk2`（或目标 hardware）导出的 state/command 名一致；若硬件
  没有该接口，先在 hardware 层补（见 [../hardwares/README.md](../hardwares/README.md) §4）；
- 增加静态/单元/实机回归，并同步本索引、[../docs/state_machine/README.md](../docs/state_machine/README.md)
  （若改 FSM）、[../tests/README.md](../tests/README.md) 与 [../todo.md](../todo.md)。

相关：[../commands/README.md](../commands/README.md)（输入与 rqt）、
[../docs/quickstart.md](../docs/quickstart.md)（启动）、
[../docs/build_test.md](../docs/build_test.md)（测试）。
