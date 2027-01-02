# Quadruped ROS2 Control

[`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control) 的 fork。
**Unitree Go2 + WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0 + ros2_control** 控制栈。
当前 `main` 已合并 **v0.0.7**：移除 Gazebo、新增 **Webots R2025a 基础适配**（RL stand-up smoke 已跑通，见
[Webots 文档](hardwares/webots_quadruped_hardware/README.md)）、配置驱动关节数；RL 3 状态 FSM +
StandUp Action 的 v0.0.6 验证见 [v0.0.6 验证记录](docs/validation/v0.0.6/README.md)。
`v0.0.8` 迭代中：新增 **G1 29-DoF 人形 passive-only 接入**（见
[g1_description](descriptions/unitree/g1_description/README.md)）；**Go2 主运动模型由 `himloco`
换成用户自训的 `walk_natural`**（225 维纯本体历史、per-leg 关节顺序；见
[walk_natural README](descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)）。

> 根 README 只保留**导航、演示和最短路径**；细节按分类维护在下面链接的文档里。
> 所有文档索引见 **[docs/README.md](docs/README.md)**；智能体接手见 [AGENTS.md](AGENTS.md)。

## 文档导航

| 我想… | 入口 | 里面有什么 |
|---|---|---|
| 先跑起来 | [Quick Start](docs/quickstart.md) | 首次安装/构建、启动 RL、rqt/Action、guide 键盘、随机摔倒演示 |
| 理解硬件接口/通信 | **[硬件层说明](hardwares/README.md)** | `ros2_control` 如何加载 `HardwareUnitree`、接口合同、为什么不用 ROS 话题也能兼容 MuJoCo/真机、新增插件清单 |
| 看 Go2 硬件插件细节 | [hardware_unitree_sdk2](hardwares/hardware_unitree_sdk2/README.md) | DDS 通道、接口/顺序映射、xacro 参数、构建与限制 |
| 看 Go2 主运动模型（v0.0.8） | [walk_natural](descriptions/unitree/go2_description/config/onnx/walk_natural/README.md) | 自训 Go2 行走策略：训练来源、225 维观测/动作契约、per-leg 关节顺序、实测与限制 |
| **Webots 仿真（v0.0.9）** | [Webots 适配指南](docs/webots.md) | Webots R2025a：物理接入修复（Robot base 自由）、GUI/headless 一键启动、StandUp + vx 行走/停止 + PS5 L2+X 验证、odometer、限制（实现细节见 [包 README](hardwares/webots_quadruped_hardware/README.md)） |
| **G1 人形（v0.0.8 passive-only）** | [g1_description](descriptions/unitree/g1_description/README.md) | G1 29-DoF：unitree_hg 硬件插件、PASSIVE 启动、eth4 接口说明、已验证的 passive smoke 与限制 |
| **PS5 手柄控制 Go2（v0.0.8）** | [PS5 手柄控制](docs/joystick/ps5_joystick_contol.md) | Windows DualSense HID 桥 → WSL UDP → ROS2：L2+X 状态相关站立/趴下，摇杆 vx/vy/rz，完整启动/排错 |
| 理解 RL 状态机 | [RL 状态机](docs/state_machine/README.md) | 3 状态、StandUp Action、command 表、门限、时序、已知问题、Excalidraw 图 |
| **用轮子和机械臂开门** | [AS2-W 操作指南](controllers/ocs2_wheel_arm_controller/README.md) · [两套仿真实测](docs/rsi/wheel_arm.md) | `bash scripts/run_wheel_arm.sh --gui`，可同时驾驶和点动六轴臂，也可一键自动开门 |
| **用 OCS2 控制 UR5 或 ABB** | [操作指南](controllers/ocs2_industrial_arm_controller/README.md) · [实测](docs/rsi/industrial_arms.md) | `bash scripts/run_industrial_arm.sh`，窗口切换机型、点动六轴或直接控制工具位姿 |
| **标定固定基座机械臂** | [独立库与数据格式](libraries/kinematic_calibration/README.md) · [公式](libraries/kinematic_calibration/ALGORITHM.md) · [仿真复验](docs/rsi/kinematic_calibration.md) | `bash scripts/run_kinematic_calibration.sh demo`，用标准 DH、Craig MDH、URDF 旋量积辨识工具、零偏和杆长 |
| 选/写控制器 | [控制器索引](controllers/README.md) | RL / guide / OCS2 / leg PD、接口与启动差异、扩展方法 |
| 用 rqt/键盘/Action | [commands/README.md](commands/README.md) | `/control_input`、StandUp Action、状态话题、rqt 与键盘/手柄 |
| 构建/测试/验证 | [构建、测试与验证](docs/build_test.md) | build/test/probe/smoke/Conan 命令、当前验证摘要、维护约定 |
| 看当前实测 | [v0.0.6 验证记录](docs/validation/v0.0.6/README.md) | Action、rqt、自动恢复、随机摔倒演示、测试计数与限制 |
| 了解环境/架构/边界 | [系统架构](docs/architecture.md) | 版本环境、两套 DDS、数据流、策略槽位、能力边界、模块地图 |
| 排错 | [Troubleshooting](docs/troubleshooting.md) | ROS/Conan/spawner/DDS/rqt/WSLg/随机演示/guide 限制 |
| 看测试断言 | [tests/README.md](tests/README.md) | 32 项 pytest、38 gtest cases、断言清单、产物 |
| 看 Conan 细节 | [conan/README.md](conan/README.md) | recipes/consumer/lock/toolchain 与集成 |
| 看未完成项/接手 | [todo.md](todo.md) · [AGENTS.md](AGENTS.md) | 未验收项与风险；当前状态/命令/代码地图 |

模块级细节：`hardwares/` → [hardwares/README.md](hardwares/README.md)；
`controllers/` → [controllers/README.md](controllers/README.md)；
`commands/` → [commands/README.md](commands/README.md)；
`libraries/` → 各包 README（[bringup](libraries/quadruped_bringup/README.md) ·
[rl_inference](libraries/rl_inference/README.md)）。

## 演示：随机摔倒 → StandUp Action 站起

[![Go2 随机摔倒后由 StandUp Action 站起（GIF 预览）](docs/validation/v0.0.6/go2_random_fall_standup_preview.gif)](docs/validation/v0.0.6/go2_random_fall_standup_demo.mp4)

▶ [完整视频 MP4（15 s · 960×784 · 1.9 MB）](docs/validation/v0.0.6/go2_random_fall_standup_demo.mp4)
· [分镜 contact sheet](docs/validation/v0.0.6/go2_random_fall_standup_contact_sheet.jpg)
· [实测指标 JSON](docs/validation/v0.0.6/random_fall_standup_metrics.json)
· [完整验证记录 §6](docs/validation/v0.0.6/README.md)

3 个随机生成摔倒姿态（`seed 20261227 + 101·i`）在 `RL locomotion` 下注入 MuJoCo，调用同一个
**StandUp Action**：`RL locomotion → PASSIVE 阻尼 0.6 s → RL stand_up → 自动 RL locomotion`。
**3/3 成功**（每次 2.41 s；交接 gz −0.99~−1.00、err 0.082–0.103 rad；2.2 s 无复倒；默认
门限未放宽）；另 8 个补充 keyframe 样本也成功（**11/11** 有效样本）。复现（WSLg + xdotool）：

```bash
bash scripts/run_random_pose_demo.sh
```

> 这是 MuJoCo 仿真样例，通过 keyframe 注入姿态；不是真实推倒动力学，任意极端姿态/
> 真实碰撞/楼梯/高台/真机仍未验证。方法与限制见
> [验证记录 §6](docs/validation/v0.0.6/README.md)。

## 演示：Webots R2025a + PS5 控制（walk_natural v13）

[![Webots R2025a 下 PS5 控制 Go2：StandUp → 行走 → 趴下 → 再起立（GIF 预览）](docs/validation/v0.0.10/webots_ps5_control_preview.gif)](docs/validation/v0.0.10/webots_ps5_control_demo.mp4)

▶ [完整视频 MP4（27.9 s · 1280×746 · 0.7 MB）](docs/validation/v0.0.10/webots_ps5_control_demo.mp4)
· [GIF 预览](docs/validation/v0.0.10/webots_ps5_control_preview.gif)
· [分镜 contact sheet](docs/validation/v0.0.10/webots_ps5_control_contact_sheet.jpg)
· [验证说明](docs/validation/v0.0.10/README.md)

Webots R2025a GUI，`walk_natural` v13，PS5 node 的 UDP 输入（L2+X / 左摇杆）：
PASSIVE → **L2+X StandUp** → RL locomotion → 左摇杆 `vx≈0.5 m/s` 8.5 s → 松杆 →
**L2+X FIXEDDOWN** → **L2+X 再次 StandUp** → RL locomotion。StandUp 两次成功；
Webots smoke（8 s 前进，默认仿真时间）实测 `body_x=1.523 m`（墙钟回退 1.598 m；8 s 是墙钟窗口）。
按键/摇杆由脚本注入 PS5 node（不是物理手按），
录制为 Windows `PrintWindow` 抓 Webots 窗口（10 fps，H.264），字幕为英文；详见
[docs/validation/v0.0.10/README.md](docs/validation/v0.0.10/README.md)。

## 硬件接口（hardwares）— 先读这篇

**`controller_manager` 不用 ROS 话题调用硬件。** 它解析 URDF 的 `<ros2_control>`：
`<plugin>` 经 `pluginlib` 解析成 `hardware_interface::SystemInterface` 子类
（`hardware_unitree_sdk2/HardwareUnitree`），再在每个 500 Hz 周期调用 `read/update/write`；
控制器通过 state/command interface 句柄取状态、写命令。`/joint_states` 等话题只是
broadcaster 的输出，不是控制器反馈输入。

**不用话题时 MuJoCo 与真机如何兼容？** `HardwareUnitree` 的 `read/write` 直接走 unitree_sdk2
的 CycloneDDS 通道（`rt/lowstate` / `rt/lowcmd` / `rt/sportmodestate`，默认 domain 1、`lo`）。
外部 `unitree_mujoco` 的 `Go2Bridge` 和真机 low-level 服务都是这些通道的对端，所以**同一个
硬件插件、同一套 URDF/接口、同一套控制器**同时适用于两者；换真机主要改 `domain`/网卡参数并
不启动仿真器（真机未验收）。换别的仿真器/硬件，则替换为另一个暴露同样接口名的
`SystemInterface` 插件，而不是加话题桥。仓库里已有 **Webots R2025a** 的示例：
`webots_quadruped_hardware/WebotsGo2System`（Webots C API + `webots_ros2_control`，
不经过 Unitree DDS/ROS 话题；同一批接口名与控制器；目前仅 RL stand-up smoke 验证）。

- **[hardwares/README.md](hardwares/README.md)** — `controller_manager` 加载链、接口契约、
  时序、MuJoCo ↔ 真机兼容表、非 Unitree 协议、接入新硬件 checklist
- [hardware_unitree_sdk2/README.md](hardwares/hardware_unitree_sdk2/README.md)
- **[webots_quadruped_hardware/README.md](hardwares/webots_quadruped_hardware/README.md)** — Webots
  适配入口（`hardwares/README.md` §3.5 说明它与 MuJoCo 路径的关系）

## 快速开始（最短路径）

```bash
cd ~/quadruped_ros2_control
bash scripts/setup_env.sh     # 首次：apt/Conan/unitree_mujoco/补丁
bash scripts/build.sh         # 12 个 ROS2 包（含 rqt、webots_quadruped_hardware 与 g1_description）
source scripts/env.sh         # 每个新终端
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
# 另开终端（同 ROS_DOMAIN_ID，默认 0）：
bash scripts/run_rqt_control.sh
ros2 action send_goal /rl_quadruped_controller/stand_up control_input_msgs/action/StandUp "{}" --feedback
```

完整步骤（含 guide 键盘、随机演示、单独调试仿真器）见
[Quick Start](docs/quickstart.md)。测试/构建命令见
[build_test.md](docs/build_test.md)。

Webots R2025a 路径（与 MuJoCo 独立，已做 RL stand-up smoke）：

```bash
source scripts/env.sh
bash scripts/run_webots.sh            # 一键起 Webots RL 栈（默认 GUI；--headless 可用）
bash scripts/run_webots_smoke.sh      # 自动 headless smoke：StandUp + vx 前进/停止
# 交互式：另开终端，rqt / StandUp Action 用法同 MuJoCo
```

详见 [docs/quickstart.md](docs/quickstart.md) §8 与
[webots_quadruped_hardware/README.md](hardwares/webots_quadruped_hardware/README.md)。

G1 29-DoF 人形（v0.0.8，**仅 PASSIVE**，不加载策略，仅 MuJoCo；WSL 下自动走 `eth4` 而非 `lo`）：

```bash
source scripts/env.sh
bash scripts/run_g1_passive.sh
```

详见 [g1_description/README.md](descriptions/unitree/g1_description/README.md) 与
[docs/quickstart.md](docs/quickstart.md) §9。

## 当前版本重点

- **RL 控制器 3 状态 FSM**：`PASSIVE / FIXEDDOWN / RL`，没有 `FIXEDSTAND`；`RL` 内部
  `stand_up → locomotion`；`command 3` 不使用、FIXEDDOWN `command 2` 不站立。
- **StandUp Action**（`/rl_quadruped_controller/stand_up`）：按状态安全路由；稳定并自动
  locomotion 后才 success；cancel 回 PASSIVE；无 timeout/retry（已知限制）。
- **自动摔倒恢复**：`RL locomotion` 重力检测 → 阻尼 → `RL stand_up` → 自动 locomotion。
- **rqt Action 页面** 与 **随机摔倒演示**（见上）。
- **Webots R2025a 真接入（v0.0.9）**：修复 `Go2.proto` 把 `Physics` 放在 `trunk` 子 Solid、
  顶层 `Robot` 无 Physics 导致 base 被 Webots 固定在静态环境的问题（旧版只动腿、不倒地/不前进）。
  现在 Robot 自身是 6.921 kg 物理体，加 GPS odometer；`bash scripts/run_webots.sh` 一键起
  Webots RL 栈（默认 GUI，`--headless`），`bash scripts/run_ps5_joystick.sh --webots` 可接 PS5。
  **当前 walk_natural v13** 在 Webots `run_webots_smoke.sh` 通过：StandUp 成功，`vx=0.5` 8 s
  body_x **1.523 m**、松杆后仍 `rl/locomotion`；PS5 控制视频见
  [Webots 演示](docs/validation/v0.0.10/README.md)。**v0.0.10 时间源**：Webots launch 默认
  `use_sim_time:=true`（`Ros2Supervisor` 发 `/clock`），MuJoCo 默认 `false`（墙钟）；Webots sim time
  smoke 统计 500/50/50 Hz、`use_sim_time:=false`/`WEBOTS_USE_SIM_TIME=false` 回退墙钟（1.598 m）。
  `gui:=true` 启动/Go2 可见性（Viewpoint + follow）与 guide 加载通过；`vy`/`rz`、低命令（v13，
  切换前 wall：vx=0.2 后退、vx=0.3 仅 0.125 m/6 s，未验收）、摔倒恢复、随机演示、`mode:=fast`、
  长时稳定性仍未验证。Gazebo 已移除。
- **配置驱动关节数（v0.0.7）**：RL 控制器的 `joints` 是关节数唯一来源，manifest
  `num_of_dofs` 必须等于 `joints.size()`；观测/动作/命令与共享 fixed 状态按 N 动态分配，
  不再写死 12（Go2 仍为 N=12，MuJoCo probe 回归通过；4-DOF manifest 单测；Webots v13 8 s
  smoke 通过，见 docs/webots.md）。
  状态机 profile/配置化仍是设计稿，见
  [docs/embodiment_profile.md](docs/embodiment_profile.md)。
- **Go2 主运动模型 `walk_natural`（v0.0.8 接入；当前权重 v13，2026-12-29 整体替换）**：
  `policy_models.rl.folder` 指向用户自训的 `Go2-Walk-Natural-Proprio` 行走策略，保留
  `stand=stand_up` 与三状态 FSM。**当前权重是 v13（checkpoint iter 11743；旧 walk_natural 权重
  已覆盖、不保留）**；225 维（5×45）term-major 纯本体历史；`action_scale=0.25`、kp=25/kd=0.5；
  **训练侧关节顺序是 per-leg FL,FR,RL,RR（不是 `stand_up` 的 joint-type-major）**。
  MuJoCo 复测：`vx=0.5` 6 s 位移 **2.018 m（~0.336 m/s）**、无跌倒；**Webots v13 smoke 8 s
  PASS**（默认 sim time，body_x 1.523 m；wall 回退 1.598 m）。完整哈希/契约/限制见
  [walk_natural README](descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)；
  控制视频见 [Webots 演示](docs/validation/v0.0.10/README.md)。
- **PS5 DualSense 手柄（v0.0.8）**：检测到 Windows 的 DualSense（USB `VID_054C&PID_0CE6`）；
  WSL2 不暴露 `/dev/input`，所以新增 Windows 侧 HID 桥 `scripts/ps5_bridge_windows.py` +
  WSL ROS 节点 `scripts/tools/ps5_control_node.py`（UDP 39876）。**一条命令
  `bash scripts/run_ps5_joystick.sh`** 会自动起 Go2 RL 栈、Windows bridge 和 WSL node
  （Ctrl+C 全停；`--no-stack`/`--no-bridge`/`--rviz` 可选）。**L2+X 是站立/趴下共用键**：
  PASSIVE/FIXEDDOWN → StandUp Action 站立；RL（站立/行走/stand_up）→ FIXEDDOWN 趴下
  （node 订阅 `fsm_state`/`rl_phase`；趴下后再按 L2+X 会重新起立）；L2+O=PASSIVE、
  L2+Square=FIXEDDOWN、L2+Triangle=取消站立；左摇杆 vx/vy、右摇杆 X=rz（标准 body 帧，
  deadzone 0.25，UDP 超时清零 twist）。详见 [docs/joystick/ps5_joystick_contol.md](docs/joystick/ps5_joystick_contol.md)。
- **统一 `/control_input`（v0.0.8）**：`control_input_msgs/msg/Inputs` = `std_msgs/Header
  header`（stamp + frame_id `base`）+ `uint8 command` + `geometry_msgs/Twist twist`。标准 body
  坐标：`linear.x=vx` 前后（+前进）、`linear.y=vy` 左右（+左）、`angular.z=rz` 旋转（+左转/CCW）；
  `linear.z=vz` / `angular.x/y` 只用于 guide debug/OCS2 或 FreeStand roll/pitch。旧 `lx/ly/rx/ry`
  和 `x=ly,y=-lx,yaw=-rx` 映射已删除；RL `walk_natural` 的 commands 观测直接取 `[vx,vy,rz]`。
  rqt/keyboard/joystick/probe/guide/OCS2 已迁移；静态 20 项 / 全量 pytest 32 项本轮通过（含 PS5 契约）。
- **G1 29-DoF 人形 passive-only（v0.0.8）**：新增 `g1_description` + `HardwareUnitreeG1`
  （`unitree_hg`）+ `passive_only` 控制器模式 + `scripts/run_g1_passive.sh`。MuJoCo 下三控制器
  active、`fsm_state=passive`、29 关节与 IMU 有真实数据；PASSIVE 零刚度下会逐步倒地，
  **没有 G1 站立/行走策略**，G1 的 action/observation 语义与 FSM profile 仍未实现。
- guide 与 RL 的状态机各自独立。新增的 [OCS2 轮臂实验](docs/rsi/wheel_arm.md)单独构建。
  原四足 OCS2、AS2-W 真机与多技能 FSM 仍见 [todo.md](todo.md)。

状态机详情：[docs/state_machine/README.md](docs/state_machine/README.md)；验证：
[docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)；能力边界：
[architecture.md](docs/architecture.md) §5。

## 新增内容放哪里

- 通用 README 维护规则见 [docs/README.md](docs/README.md)：**README 只做导航和最短路径**；
  内容变长就写到对应分类文档并在 `docs/README.md` 登记。
- 硬件/接口/通信 → [hardwares/README.md](hardwares/README.md) 与对应包 README；
  状态机/接口/门限 → [docs/state_machine/README.md](docs/state_machine/README.md) + 图；
  验证结果/媒体 → 当前 `docs/validation/v0.0.x/`（只留当前版本）；
  未验收项与风险 → [todo.md](todo.md)；Webots 的机制/限制/验证分别写在
  [Webots README](hardwares/webots_quadruped_hardware/README.md) 与 `hardwares/README.md` §3.5。
- 智能体接手/构建测试约定见 [AGENTS.md](AGENTS.md)。

## 许可与上游

- 上游：[legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)；
  fork：[LsqyRobot/quadruped_ros2_control](https://github.com/LsqyRobot/quadruped_ros2_control)。
  [unitree_mujoco](https://github.com/legubiao/unitree_mujoco)、
  [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)、
  [MuJoCo 4.2.0](https://github.com/google-deepmind/mujoco)、[Conan 2](https://docs.conan.io/2/)。
- 许可：根目录 [LICENSE](LICENSE)（Apache-2.0）；第三方归属见 `LICENSES/`、上游仓库与
  `conan/recipes/*/licenses/`。
