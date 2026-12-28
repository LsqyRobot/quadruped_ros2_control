# Quick Start（WSL2 + ROS2 Humble）

> 目标：从干净工作区启动 MuJoCo + RL 控制栈，用 rqt 或 Action 调一次站立；并知道每个
> 步骤的详细文档在哪。构建/测试/验证命令汇总在 [build_test.md](build_test.md)；出错先看
> [troubleshooting.md](troubleshooting.md)。

前提：Windows 11 + WSL2（Ubuntu 22.04，WSLg 可用）、ROS2 Humble、约 5 GB 可用磁盘；
首次安装会编译 MuJoCo/Conan 依赖与 `unitree_mujoco`。环境细节见 [architecture.md](architecture.md)。

## 1. 首次安装与构建

```bash
cd ~/quadruped_ros2_control

# 首次：apt 依赖、Conan 2、固定版本 unitree_mujoco/unitree_sdk2、补丁与 unitree_mujoco 构建
bash scripts/setup_env.sh

# 构建 12 个 ROS2 包（含 rqt、webots_quadruped_hardware 与 g1_description）
bash scripts/build.sh

# 每个新终端都要 source，设置 ROS2 Humble + workspace + FastDDS + Conan runtime
source scripts/env.sh
```

- 构建脚本：`scripts/build.sh`（Conan toolchain、`--symlink-install`）；不要求直接
  `colcon build` 整个仓库（OCS2 等可选依赖缺失会让它失败）。见 [build_test.md](build_test.md)。
- 外部 `unitree_mujoco` 位于 `~/quadruped_deps/unitree_mujoco`；`scripts/setup_env.sh` 负责
  clone/补丁/构建，`scripts/run_mujoco.sh` 可单独启动它。

## 2. 启动 RL 控制栈

```bash
ros2 launch rl_quadruped_controller mujoco.launch.py \
  pkg_description:=go2_description use_rviz:=false
```

默认行为：先启动外部 `unitree_mujoco`（约 3 s），再启动 `robot_state_publisher`、
`controller_manager`（`ros2_control_node`）、`joint_state_broadcaster`、
`imu_sensor_broadcaster` 和 `rl_quadruped_controller`。`use_rviz:=true` 会同时开 RViz。

- `start_sim:=false`：已有仿真器在跑时不要重复启动。
- `control_executor:=multi`：仅 guide 使用；默认 `single`（仓库内 `quadruped_control_node`）。
- 默认 `update_rate: 500`；`bridge_rate_hz:=500` 与它保持一致（launch 不一致时会 warning）。
- 机器人启动为 **PASSIVE**；RL 只能由 **StandUp Action** 或摔倒恢复进入，不能靠键盘/旧
  `command 3` 进入。完整状态机见 [state_machine/README.md](state_machine/README.md)。

> v0.0.8 起主运动模型为自训的 **walk_natural**（替换 himloco；225 维纯本体历史，per-leg
> 关节顺序）。`/control_input` 统一为 `header(stamp) + command + body Twist`：`vx` 前后
> （+前进）、`vy` 左右（+左）、`rz` 旋转（+左转/CCW）。前进速度用 `vx`（m/s），**建议 0.5**；
> `0.15` 时几乎原地不动。详见
> [walk_natural README](../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)
> 与 [commands/README.md](../commands/README.md)。
> 健康检查仍用 `bash scripts/run_rl_pipeline_probe.sh`（现在前进命令是 `vx=0.5`、6 s）。

## 3. 无手柄操作：rqt 或 Action

另开终端（同一 `ROS_DOMAIN_ID`；手动 launch/rqt 默认都是 0）：

```bash
bash scripts/run_rqt_control.sh
# 等价于：ros2 run rqt_gui rqt_gui -s RlFsmControl
```

rqt 页面（详见 [../commands/rqt_rl_fsm_control/README.md](../commands/rqt_rl_fsm_control/README.md)）：

- 绿色 **调用站立 StandUp Action**：发真实 Action goal（feedback/result/cancel）；
  没有“进入 RL”按钮/旧一键 command 宏。
- `阻尼 PASSIVE(1)`、`趴下 FIXEDDOWN(2)`、`停止移动 / 取消站立`；RL locomotion 速度
  vx/vy/rz 的发送/停止（仅 locomotion 且无 Action pending 时可发，值锁存）。
- **PASSIVE 的 Action 会先走安全路线**：FIXEDDOWN → 1.8 s dwell → `RL stand_up` →
  `RL locomotion`（约 3.7 s）；已经 FIXEDDOWN 时约 1.8 s；RL locomotion 调 Action 先
  PASSIVE 阻尼 0.6 s。
- 需要 `policy_models.stand`（默认 `stand_up`）与 `policy_models.rl`；否则 Action server
  不启动或 RL 不可达。模型槽位配置见 [architecture.md](architecture.md) §4。

也可以直接用 Action：

```bash
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

### PS5 DualSense 手柄（v0.0.8，一条命令）

WSL2 看不到 Windows 上的 PS5 手柄，用 Windows HID 桥 + WSL ROS2 节点；**一条命令**自动起
Go2 RL 栈（若未运行）、Windows 桥和 WSL node：

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
bash scripts/run_ps5_joystick.sh
```

Ctrl+C 一起停 node/bridge/脚本启动的 RL 栈；已有 Go2 RL 栈加 `--no-stack`，只跑 node 加
`--no-bridge`，带 RViz 加 `--rviz`。**L2+X 是站立/趴下共用键**：PASSIVE/FIXEDDOWN 时按 →
StandUp Action 站立（同绿色按钮）；RL（站立/行走/stand_up）时按 → FIXEDDOWN 趴下；趴下后再按
→ 重新起立（node 订阅 `fsm_state`/`rl_phase` 判断状态；状态未到会忽略并 warning）。
L2+O=PASSIVE、L2+Square=FIXEDDOWN、L2+Triangle=取消站立；左摇杆=vx/vy、右摇杆 X=rz（标准
body 帧），松开/断联清零 twist。日志在 `build/ps5_joystick/`；手动分步方式、参数与排错见
[ps5_joystick_contol.md](joystick/ps5_joystick_contol.md)。

Action 名称/字段、各状态路由、cancel/command 覆盖、gate 门限见
[state_machine/README.md](state_machine/README.md)。

## 4. Guide 控制器（独立的另一套 FSM）

`unitree_guide_controller` 是保留的 guide 控制器；它有自己的 `PASSIVE / FIXEDDOWN /
FIXEDSTAND / TROTTING` 等 FSM，**与 RL 的 3 状态 FSM 互相独立**。启动：

```bash
ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description
bash scripts/run_keyboard.sh    # 另一终端；键盘输入只给 guide 用
```

Guide 键盘：`2` → 等 2–3 s → `2`（PASSIVE→FIXEDDOWN→FIXEDSTAND）→ `4`（TROTTING）→
连按 `W` 加速；空格清零；`2` 回 FIXEDSTAND；`1` 回 PASSIVE。
详见 [../commands/keyboard_input/README.md](../commands/keyboard_input/README.md)。
**RL 不使用键盘输入**。

## 5. 随机摔倒演示（WSLg + xdotool）

```bash
bash scripts/run_random_pose_demo.sh
```

生成 3 个随机摔倒 keyframe 场景（默认 seed `20261227`）并逐个跑完整
控制器 → `RL locomotion` → 换随机姿态 → StandUp Action → 保持 2.2 s；产物在
`build/fallen_pose_demo/` 与 `build/random_pose_demo/`。脚本用 `ROS_DOMAIN_ID=55`，会
清理残留 sim/controller，**不要与手动 rqt 栈同时跑**。详细方法/限制见
[validation/v0.0.6/README.md](validation/v0.0.6/README.md) §6。

## 6. 单独调试仿真器

```bash
bash scripts/run_mujoco.sh      # 只启动 unitree_mujoco；之后用 start_sim:=false 接控制栈
```

`unitree_mujoco` 与 `hardware_unitree_sdk2` 通过 CycloneDDS 通信（默认 `lo`、domain 1），
不是 ROS 话题；两者的 domain/网卡必须一致。原理、真机切换与通信兼容见
[../hardwares/README.md](../hardwares/README.md)。

## 8. Webots 仿真（R2025a；v0.0.9 已接入物理/行走/PS5）

Webots 路径与 MuJoCo 相互独立：**同一个 RL controller、同一个 StandUp Action、同一个 rqt 页、
同一个 PS5 node**，只是硬件换成了 `webots_quadruped_hardware/WebotsGo2System`（Webots C API，
不经过 Unitree DDS/ROS 话题），`controller_manager` 内嵌在 Webots external controller 进程。
**不要同时跑 MuJoCo 栈**（两者默认 `ROS_DOMAIN_ID=0`，且 Webots 单实例用端口 1234）。

前置：Webots **R2025a** Linux 版（本机 `/usr/local/webots/webots`）；`webots_ros2_control` /
`webots_ros2_driver` 2025.0.0（`scripts/setup_env.sh`）；`bash scripts/build.sh`（12 包）后
`source scripts/env.sh`。

```bash
# 一键起 Webots + RL 栈（默认 GUI；--headless = --no-rendering）
bash scripts/run_webots.sh
bash scripts/run_webots.sh --headless

# 另开终端（同 ROS_DOMAIN_ID，默认 0）：用法和 MuJoCo 一样
bash scripts/run_rqt_control.sh
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback

# PS5 手柄（自动起 Webots 栈（默认显示窗口）+ Windows HID 桥 + WSL node）
bash scripts/run_ps5_joystick.sh --webots
# 无窗口：bash scripts/run_ps5_joystick.sh --webots --webots-headless
bash scripts/run_webots_smoke.sh     # 自动 headless：StandUp + vx=0.5（8 s）位移检查
WEBOTS_USE_SIM_TIME=false bash scripts/run_webots_smoke.sh  # 墙钟回退（默认仿真时间）
```

v0.0.9 修复了旧 `Go2.proto` 把 `Physics` 放在 `trunk` 子 Solid、顶层 `Robot` 无 Physics 导致
**base 被 Webots 固定在静态环境**的问题（以前只会动腿，不倒地也不前进）：现在 Robot 自身是
6.921 kg 物理体，IMU/GPS/关节直接挂在其下；并新增 GPS `odometer`（`position.x/y/z`、
`velocity.x/y/z`）。另修了 `go2_webots.wbt` 的 `Viewpoint`（旧朝向背对原点，3D 区只看到天空；
现在朝向 Go2 并 `follow "go2"`），GUI 里能直接看到 Go2 起立/行走。**旧权重实测**：PASSIVE→StandUp→
RL locomotion；`vx=0.5` 3 s body-frame 前进 0.546 m，
零指令后仍在 `rl/locomotion`；PS5 L2+X 状态切换（起立→趴下→再起立）在 Webots 通过；
`gui:=true` 启动通过、`unitree_guide_controller` 可加载 active。**以上 0.546 m / PS5 是旧权重
（已被 v13 替换）的结果**；当前 v13 在 Webots 8 s smoke **PASS**（默认 sim time，`body_x=1.523 m`；
墙钟回退 1.598 m），MuJoCo 复测通过（6 s 2.018 m）；PS5 控制视频见
[validation/v0.0.10](validation/v0.0.10/README.md)。**时间源（v0.0.10）**：Webots launch 默认
`use_sim_time:=true`（`Ros2Supervisor`→`/clock`；`bash scripts/run_webots.sh use_sim_time:=false`
或 `WEBOTS_USE_SIM_TIME=false` 回退墙钟），MuJoCo 默认墙钟；策略 50 Hz 采样由 controller 时间戳
驱动，sim smoke 统计 500/50/50 Hz（sim）。低命令（v13，切换前 wall：vx=0.2 后退、vx=0.3 仅
0.125 m/6 s）未验收。
**仍未验证**：`vy`/`rz`、摔倒
恢复、随机演示、cancel、`mode:=fast`、长时稳定、guide 运动、GUI 内逐项操作。完整参数、架构与
限制：[../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md)
与 [webots.md](webots.md)。

## 9. G1 29-DoF 人形（v0.0.8 passive-only）

G1 复用同一个 `rl_quadruped_controller`，但当前**强制 `passive_only: true`**：不加载任何
`policy_models`，`/control_input` 与 StandUp Action 都被忽略，只执行 `PASSIVE` 的
`kp=0, kd=1` 关节阻尼。**没有 G1 站立/行走策略，G1 会在重力下逐渐倒地，这是预期行为。**

```bash
source scripts/env.sh
bash scripts/run_g1_passive.sh          # 自动选择 default-route 网卡（本机 eth4）
# 查看：
ros2 control list_controllers
ros2 topic echo /rl_quadruped_controller/fsm_state --once
ros2 topic echo /joint_states --once
ros2 topic echo /imu_sensor_broadcaster/imu --once
```

- 组成：`g1_description`（29-DoF URDF/网格/配置）+ `hardware_unitree_sdk2/HardwareUnitreeG1`
  （`unitree_hg` LowCmd/LowState）+ `passive_only` 控制器模式；MuJoCo 侧用 `-r g1`（默认
  `scene.xml` 的 29-DoF G1）。
- **WSL 网络接口坑**：`unitree_hg::LowState_` 约 2092 B，在 `lo` 上跨进程收不到；`Go2` 的
  1180 B LowState 在 `lo` 正常。`run_g1_passive.sh` 会自动取 default-route 的 multicast-capable
  接口（本机 `eth4`），同时传给 simulator 与硬件参数；如自动选择不对，可用
  `G1_DDS_INTERFACE=<iface> bash scripts/run_g1_passive.sh`。Go2 默认仍用 `lo`，不受影响。
- 已实测：3 控制器 active、`fsm_state=passive`、`/joint_states` 29 个关节非零、
  IMU 有有效四元数/角速度/加速度；细节、限制与排错见
  [../descriptions/unitree/g1_description/README.md](../descriptions/unitree/g1_description/README.md)。
- 未做：G1 策略/平衡/行走、23-DoF/带手版本、Webots G1、真机、自动弹力带。

## 10. 下一步

- 硬件/接口/MuJoCo ↔ 真机兼容：[../hardwares/README.md](../hardwares/README.md)
- Webots 适配：[../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md)
- G1 人形（passive-only）：[../descriptions/unitree/g1_description/README.md](../descriptions/unitree/g1_description/README.md)
- 状态机与图：[state_machine/README.md](state_machine/README.md)
- 构建、测试与当前验证：[build_test.md](build_test.md)、
  [validation/v0.0.6/README.md](validation/v0.0.6/README.md)
- 常见问题：[troubleshooting.md](troubleshooting.md)
