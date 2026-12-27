# g1_description — Unitree G1 29-DoF（v0.0.8 passive-only 接入）

把 **Unitree G1 29-DoF 人形**接到本仓库的 `rl_quadruped_controller` 的 **PASSIVE 模式**：
控制器只保持 `kp=0, kd=1` 的关节阻尼，不加载任何策略，不接受运动指令，也不做 StandUp /
fall recovery。这是 G1 本体的第一步接入，**不是**可站立的 G1 控制方案，也不支持行走。

> 当前只在 **MuJoCo（`unitree_mujoco` 的 G1Bridge）** 上做 passive 接入；
> Webots 版 G1 尚未适配。动作/观测语义仍是动态 DOF 之后的后续工作
> （见 [docs/embodiment_profile.md](../../../docs/embodiment_profile.md) 与 [todo.md](../../../todo.md)）。

## 1. 模型来源与改动

- URDF 和 STL 网格来自官方
  [`unitreerobotics/unitree_ros`](https://github.com/unitreerobotics/unitree_ros)
  的 `robots/g1_description/`，采用 **`g1_29dof_rev_1_0.urdf`**（29 个 actuated joints：
  12 腿 + 3 腰 + 14 臂）和它引用的 35 个 STL（约 19 MB）。
- 仓库内做了以下适配（原始文件仍可从上 upstream 对照）：
  - `xacro/robot.xacro`：URDF 副本，移除 `<mujoco>` 标签，网格路径改为
    `package://g1_description/meshes/...`，加入 `xacro/ros2_control.xacro` include；
  - `xacro/ros2_control.xacro`：29 个 `<joint>`（command: position/velocity/effort/kp/kd；
    state: position/velocity/effort）+ `imu_sensor`（10 个字段）；硬件 plugin
    `hardware_unitree_sdk2/HardwareUnitreeG1`；
  - `config/robot_control.yaml`、RViz 配置、`launch/visualize.launch.py`、本包构建文件。
- 许可证：**BSD-3-Clause**（见 [LICENSE](LICENSE)，上游版权声明保留）。原始 `unitree_ros`
  还包含其他 G1 变体/网格（23-DoF、带手版本、Inspire 手等），本仓库**没有**全部引入。

## 2. 一键 passive 启动（MuJoCo）

前置：`bash scripts/setup_env.sh`（unitree_mujoco 已包含 G1 模型和 G1Bridge）、
`bash scripts/build.sh`（当前 12 个包）、`source scripts/env.sh`；WSLg/X display 可用。

```bash
source scripts/env.sh
bash scripts/run_g1_passive.sh
# 等价于（接口名由下面的自动选择得到）：
# G1_DDS_INTERFACE=eth4 ros2 launch quadruped_bringup mujoco.launch.py \
#   pkg_description:=g1_description \
#   controller:=rl_quadruped_controller \
#   sim_robot:=g1 sim_interface:=eth4 use_rviz:=false
```

- `run_g1_passive.sh` 默认 `use_rviz:=false`（MuJoCo 窗口仍打开）；追加 `use_rviz:=true`
  可同时开 RViz（G1 的 Fixed Frame 是 `pelvis`）。
- `unitree_mujoco` 的 `-r g1` 使用 `unitree_robots/g1/scene.xml`（29-DoF G1）。
  `HardwareUnitreeG1` 通过 `unitree_hg` 的 `rt/lowcmd` / `rt/lowstate` 和 G1Bridge 通信：
  29 个关节 + IMU；没有 foot_force/odometer。

### DDS 网络接口的坑（WSL，已验证）

`unitree_hg::LowState_` 约 **2092 B**；在 WSL 的 loopback `lo` 上，**跨进程的 hg LowState 收不到**
（同进程自发自收可以；Go2 的 1180 B LowState 在 `lo` 上正常，hg LowCmd 1004 B 也正常）。这是
当前 WSL/CycloneDDS 链路下的实际限制，不是代码没读 state。

- `scripts/run_g1_passive.sh` 会自动选 **default route 的 multicast-capable 接口**（本机是 `eth4`），
  同时作为 `sim_interface:=...` 传给 `unitree_mujoco`，并导出 `G1_DDS_INTERFACE` 给
  `g1_description/xacro/ros2_control.xacro` 的 `network_interface` 参数（Go2 仍用 `lo`，不受影响）。
- 如自动选择不对：`G1_DDS_INTERFACE=<iface> bash scripts/run_g1_passive.sh`；查看接口
  `ip -br addr`；`G1_DDS_INTERFACE`/sim 的 `-n` 必须一致，domain 两边都是 1。
- 直接跑 launch 时也要设置：`G1_DDS_INTERFACE=eth4` + `sim_interface:=eth4`；默认 fallback 是
  `eth4`（仅本机 WSL 环境）。
- 验证点：`/joint_states` 有 29 个非零关节位置、`/imu_sensor_broadcaster/imu` 有有效四元数/
  角速度/加速度；`/rl_quadruped_controller/fsm_state` 为 `passive`。
- 控制器配置 `rl_quadruped_controller.ros__parameters.passive_only: true`：**不加载
  `policy_models`**，`/rl_quadruped_controller/fsm_state` 始终是 `passive`，`/control_input`
  的 command 与 StandUp Action 都被忽略；`joint_state_broadcaster` 与
  `imu_sensor_broadcaster` 正常发布。

查看：

```bash
ros2 control list_controllers
ros2 topic echo /rl_quadruped_controller/fsm_state --once
ros2 topic echo /joint_states --once
ros2 topic echo /imu_sensor_broadcaster/imu --once
```

**预期行为**：PASSIVE 是零刚度阻尼，G1 会在重力下逐渐下蹲/倒地；这**不是故障**，也不代表
已经实现站立平衡。若只想观察悬挂姿态，可在 `unitree_mujoco` 开启弹力带
（`simulate/config.yaml` 的 `enable_elastic_band: 1` 并在 UI 中按文档操作）；本仓库脚本
不自动修改全局 `config.yaml`，以免影响 Go2。

**实测（2026-12-27，WSL2，G1 29-DoF，eth4）**：三控制器 active、`fsm_state=passive`；
`/joint_states` 29 个关节位置非零（PASSIVE 阻尼下逐步倒地）；`/imu_sensor_broadcaster/imu`
有有效 orientation/angular_velocity/linear_acceleration；无 ERROR。此结果只证明 G1 的
description + `unitree_hg` 硬件状态链路 + PASSIVE 启动成立，**不是站立/行走/策略验证**。

## 3. 硬件插件 `HardwareUnitreeG1`

`hardwares/hardware_unitree_sdk2/src/HardwareUnitreeG1.cpp`（与 Go2 的
`HardwareUnitree` 同包，共享 `crc32.h`）：

- `unitree_hg::msg::dds_::LowCmd_` / `LowState_`（数组 35 个 motor 槽，G1 29-DoF 用 0..28）；
  关节按 **名称** 映射到 `unitree_hg` 的 G1 motor 顺序，不依赖 controller `joints` 列表顺序。
- 启动默认 `kp=0, kd=1`（安全被动阻尼），`StatePassive::enter()` 同样下发
  `kp=0, kd=1, q=dq=tau=0`。`PASSIVE` 期间控制器的每周期命令来自
  `StatePassive`，硬件 `write()` 转为 `motor_cmd` 并计算 CRC。
- 29-DoF G1 的关节顺序：`left_hip_pitch`, `left_hip_roll`, `left_hip_yaw`, `left_knee`,
  `left_ankle_pitch`, `left_ankle_roll`, `right_*`（6 个），`waist_yaw/roll/pitch`,
  `left_shoulder_pitch/roll/yaw`, `left_elbow`, `left_wrist_roll/pitch/yaw`,
  `right_*`（7 个）——和 `g1_joint_index_dds.md` 一致。
- IMU：`quaternion`（w,x,y,z）+ `gyroscope` + `accelerometer` 映射为 `imu_sensor` 的 10 个
  state interface；`imu_sensor_broadcaster` 的 `frame_id` 在仿真中取 `pelvis`。
- 限制：当前只支持 **29-DoF** 模型（23-DoF/带手版本会 size check 失败）；`LowState` 的
  CRC 未校验（`unitree_mujoco` 的 G1Bridge 不填 `crc`；真机需补验）；`mode_pr=0`、
  `mode_machine` 取最近一次 LowState；真机/安全逻辑未验证。

## 4. `robot_control.yaml` 要点

- `controller_manager.update_rate: 500`，与 launch 的 `bridge_rate_hz` 默认 500 对齐。
- 只声明并 spawn：`joint_state_broadcaster`、`imu_sensor_broadcaster`、
  `rl_quadruped_controller`。
- `rl_quadruped_controller`: `robot_pkg: g1_description`、`passive_only: true`、
  `joints` 29 个、`command_interfaces` 5 类、`state_interfaces` 3 类、`imu_name: imu_sensor`；
  **没有 `policy_models` / `stand_pos` / `down_pos`**（passive_only 不需要）。
- `passive_only` 是 v0.0.8 为无策略本体/本轮 G1 新增的 RL 控制器参数；Go2 默认 `false`，
  行为不变。

## 5. 当前未做 / 风险

- **只有 PASSIVE**：没有 G1 站立/平衡/行走策略、没有 StandUp Action、没有 fall recovery；
  没有 G1 的 action/observation 语义（轮足/人形动作组、全身观测等仍是 todo）。
- 没有自动弹力带/吊带；G1 在 PASSIVE 下会倒。没有自碰撞/关节限位外的额外安全层。
- 只验证 MuJoCo 29-DoF + `unitree_hg` 仿真桥；**Webots 未适配**，23-DoF/带手 G1 未接入，
  真机未验证。
- 没有 G1 的 pytest 运行态测试；仅有静态 description/config/plugin 契约测试。详细限制见
  [todo.md](../../../todo.md) 的 G1/人形小节。

## 6. 相关文件

- [xacro/robot.xacro](xacro/robot.xacro) · [xacro/ros2_control.xacro](xacro/ros2_control.xacro)
- [config/robot_control.yaml](config/robot_control.yaml) · [launch/visualize.launch.py](launch/visualize.launch.py)
- [../../../scripts/run_g1_passive.sh](../../../scripts/run_g1_passive.sh)
- [../../../hardwares/hardware_unitree_sdk2/README.md](../../../hardwares/hardware_unitree_sdk2/README.md)
- [../../../docs/embodiment_profile.md](../../../docs/embodiment_profile.md)
