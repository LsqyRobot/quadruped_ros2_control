# 系统架构、环境与当前能力边界

> 本文说明当前验证环境的版本、DDS/数据流、策略槽位和能力边界；quick start 见
> [quickstart.md](quickstart.md)，硬件接口的 controller_manager 机制见
> [../hardwares/README.md](../hardwares/README.md)，RL 状态机见
> [state_machine/README.md](state_machine/README.md)。

## 1. 模块地图

| 目录 | 角色 | 入口文档 |
|---|---|---|
| [hardwares/hardware_unitree_sdk2](../hardwares/hardware_unitree_sdk2/README.md) | `ros2_control` 硬件插件；unitree_sdk2/CycloneDDS ↔ state/command interface | [hardwares/README.md](../hardwares/README.md) |
| [hardwares/webots_quadruped_hardware](../hardwares/webots_quadruped_hardware/README.md) | Webots R2025a 的 Go2 硬件插件（`WebotsGo2System`，Webots C API；复用同一控制器） | [Webots README](../hardwares/webots_quadruped_hardware/README.md) |
| [controllers/rl_quadruped_controller](../controllers/rl_quadruped_controller/README.md) | 当前重点：3 状态 FSM + RL stand_up/locomotion + Action | [controllers/README.md](../controllers/README.md) |
| [controllers/unitree_guide_controller](../controllers/unitree_guide_controller/README.md) | 独立的 guide FSM（FIXEDSTAND/TROTTING 等） | [controllers/README.md](../controllers/README.md) |
| [controllers/ocs2_quadruped_controller](../controllers/ocs2_quadruped_controller/README.md) | OCS2 可选模块（依赖未装/未验收） | [controllers/README.md](../controllers/README.md) |
| [controllers/leg_pd_controller](../controllers/leg_pd_controller/README.md) | 可选 PD 控制器（effort-only 硬件） | [controllers/README.md](../controllers/README.md) |
| [commands/](../commands/README.md) | `/control_input`、StandUp Action、rqt、键盘/手柄 | [commands/README.md](../commands/README.md) |
| [libraries/quadruped_bringup](../libraries/quadruped_bringup/README.md) | 共享 `mujoco.launch.py`（robot_description、controller_manager、spawner、仿真器） | [quickstart.md](quickstart.md) |
| [libraries/rl_inference](../libraries/rl_inference/README.md) | TorchScript / ONNX Runtime / MNN 后端与观测历史 | [rl_quadruped_controller README](../controllers/rl_quadruped_controller/README.md) |
| [libraries/controller_common](../libraries/controller_common/) | FSM 基类、`StatePassive`、`StateFixedDown` 等 | [state_machine/README.md](state_machine/README.md) |
| [descriptions/unitree/go2_description](../descriptions/unitree/go2_description/README.md) | Go2 xacro/URDF、`<ros2_control>`、控制参数、模型资产、RViz | [hardwares/README.md](../hardwares/README.md) |
| [descriptions/unitree/g1_description](../descriptions/unitree/g1_description/README.md) | G1 29-DoF 人形 xacro/URDF+网格、`HardwareUnitreeG1`、passive-only 配置（v0.0.8） | [g1_description/README.md](../descriptions/unitree/g1_description/README.md) |
| [descriptions/unitree/as2w_description](../descriptions/unitree/as2w_description/README.md) | AS2-W 官方 URDF+STL（轮足集成待办） | [todo.md](../todo.md) §5 |
| [scripts/](../scripts/) | 安装、构建、启动、测试、probe、随机演示、工具 | [build_test.md](build_test.md) |
| [docs/validation/v0.0.6](../docs/validation/v0.0.6/README.md) | 当前版本验证记录与媒体 | [validation/v0.0.6/README.md](validation/v0.0.6/README.md) |

## 2. 当前验证环境

| 项 | 版本 / 说明 |
|---|---|
| 系统 | Windows 11 + WSL2，Ubuntu 22.04.5 LTS（WSLg，OpenGL 4.1） |
| ROS2 | Humble（`/opt/ros/humble`，推荐 `ros-humble-desktop`） |
| ros2_control | `controller_manager` 2.54.4；guide 用仓库内 `quadruped_control_node`，默认 SingleThreadedExecutor（`control_executor:=multi` 可回退）；RL 用 stock `ros2_control_node` |
| 默认关节/腿顺序 | **FL, FR, RL, RR**；Unitree SDK wire 顺序 FR, FL, RR, RL 由 `HardwareUnitree` 按名称映射 |
| MuJoCo | 4.2.0（Conan 包；`unitree_mujoco` 使用其 C++ SDK） |
| unitree_sdk2 | `be1afa825809fab7b0f1ebd42db6c25a6e080cdb`（Conan；含 bundled CycloneDDS） |
| Conan | 2.36.0（venv `~/.local/venvs/conan`，cache `~/.conan2`） |
| 推理后端 | 默认 **ONNX Runtime 1.18.1**；也可构建/使用 libtorch 2.5.0、MNN 3.0.0 |
| ROS2 RMW | `rmw_fastrtps_cpp`（`scripts/env.sh` 默认） |
| Unitree DDS | CycloneDDS，`interface=lo`、`domain_id=1`（外部 `unitree_mujoco`） |
| 显示 | WSLg（`DISPLAY=:0`）；MuJoCo GUI 需要窗口 |
| Webots（可选） | R2025a，`/usr/local/webots/webots`；`webots_ros2_control`/`webots_ros2_driver` 2025.0.0（apt）；headless `gui:=false` |

> 不要在同一工作区混用 ROS2 Jazzy；本仓库是 Humble 回移。只在 x86_64 WSL2 + WSLg 验证；
> 原生 Ubuntu、ARM64、Docker/其它 GPU 未验证（见 [todo.md](../todo.md) §7）。

## 3. 数据流与两套 DDS

```text
unitree_mujoco（Go2Bridge）
   │ CycloneDDS：lo / domain_id=1
   │ rt/lowstate ↑   rt/lowcmd ↓   rt/sportmodestate ↑
   ▼
ros2_control_node / controller_manager（FastDDS）
   ├─ hardware_unitree_sdk2 : HardwareUnitree
   ├─ rl_quadruped_controller : 3 状态 FSM + StandUp Action + fall recovery
   ├─ unitree_guide_controller : 独立 FSM（保留）
   ├─ joint_state_broadcaster → /joint_states
   ├─ imu_sensor_broadcaster → /imu_sensor_broadcaster/imu
   └─ robot_state_publisher → /robot_description, /tf
外部输入：rqt 页 / Action Client / keyboard_input → /control_input（control_input_msgs/Inputs：
  Header(stamp) + command + body Twist；vx=linear.x 前后、vy=linear.y 左右、rz=angular.z 旋转）
```

- **Unitree 侧**用 CycloneDDS（`lo`，domain 1）与 `HardwareUnitree` 的
  `ChannelPublisher/ChannelSubscriber` 对接；**ROS2 侧**用 FastDDS
  （`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，不要改成 cyclonedds）。
- **controller ↔ hardware 不走 ROS 话题**：控制器通过 state/command interface 句柄读写；
  `/joint_states`、IMU 话题是 broadcaster 的输出。完整机制与 MuJoCo/真机兼容原理见
  [../hardwares/README.md](../hardwares/README.md)。
- **ROS domain**：手动 launch/rqt 默认 `0`；`run_tests.sh` 为 `43`
  （`QUADRUPED_TEST_ROS_DOMAIN_ID` 可覆盖）；`verify_mujoco_sim.sh` 为 `42`；
  `run_rl_pipeline_probe.sh` 为 `43`；随机摔倒演示为 `55`；unitree DDS domain 固定为 1
  （需与 hardware 参数一致）。
- 外部 `unitree_mujoco` 在 `~/quadruped_deps/unitree_mujoco`；
  `scripts/setup_env.sh` 负责依赖、补丁与 Conan 构建；`scripts/build.sh` 用
  `build/conan/conan_toolchain.cmake` 构建 12 个 ROS2 包（v0.0.6 验证时 10 个，v0.0.7 新增
  `webots_quadruped_hardware`，v0.0.8 新增 `g1_description`）。
- **Webots 路径（可选，v0.0.7 基础适配）**：不经过 Unitree DDS——`webots_ros2_driver` 的
  external controller 进程内加载 `webots_ros2_control::Ros2Control` 插件，再由
  `webots_quadruped_hardware/WebotsGo2System` 通过 Webots C API 读写电机/传感器；controller_manager
  内嵌在同一进程。接口名与 MuJoCo 路径相同；已验证 RL stand-up smoke，详见
  [webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md)。
- **时间源（v0.0.10）**：launch 参数 `use_sim_time`。MuJoCo 默认 `false`（墙钟）；Webots 默认
  `true`（launch 追加 `Ros2Supervisor`，`ros2_supervisor.py` 发 `/clock`，driver/controller_manager
  用仿真时间）。`PolicyState` 50 Hz 采样/StandUp feedback 跟随 controller update 时间戳（无墙钟
  sampler 线程），FSM dwell/gate/fall 是 500 Hz tick 计数、随所选时间源。PS5 node 与探针的等待
  窗口仍墙钟。详见 [webots.md](webots.md) 的“时间源”。
- **G1 人形路径（v0.0.8，passive-only）**：`g1_description` 29-DoF + `HardwareUnitreeG1`（`unitree_hg`
  LowCmd/LowState）+ `rl_quadruped_controller` 的 `passive_only: true`；不加载策略，只执行
  PASSIVE 阻尼。MuJoCo 用 `-r g1`；WSL 下 hg LowState（2092 B）在 `lo` 上跨进程收不到，G1 脚本
  自动用 default-route 接口（本机 `eth4`）并同时配置 simulator 与 hardware（Go2 仍用 `lo`）。
  详见 [g1_description/README.md](../descriptions/unitree/g1_description/README.md)。

## 4. 策略槽位 / 模型资产

```yaml
rl_quadruped_controller:
  ros__parameters:
    policy_models:
      rl:    {folder: walk_natural}    # 主运动模型（v0.0.8 自训）：stand_up 稳定后自动切它
      stand: {folder: stand_up}   # 模型站立（getup，仅 RL stand_up phase）
      # down 未配置 -> FIXEDDOWN 使用 PD 轨迹
```

- 资产位于 `descriptions/unitree/go2_description/config/{onnx,pytorch,mnn}/<folder>/`；
  默认 `inference_backend: onnx`，**启动时一次性加载**，运行时不切换后端/模型。
- `stand_up` 关键参数：`auto_stand_to_rl: true`、`stand_complete_gravity_z: -0.90`、
  `stand_complete_joint_error: 0.35`、`stand_complete_hold_seconds: 0.30`；另外
  `PolicyState` 的 stand_up phase 最短 **1.8 s**（不是 FSM dwell）。
- `rl` 与 `stand` 槽都是必需项；`down` 未配置时 FIXEDDOWN 由 PD 轨迹处理。
  槽位、manifest 字段、观测/动作细节见
  [controllers/rl_quadruped_controller/README.md](../controllers/rl_quadruped_controller/README.md)。

## 5. 当前能力与边界

| 能力 | 状态 |
|---|---|
| WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0（WSLg） | ✅ 已验证 |
| `hardware_unitree_sdk2` + `ros2_control`（`controller_manager` 500 Hz tick） | ✅ 已验证（MuJoCo） |
| RL 3 状态 FSM、StandUp Action、`RL` 内部 `stand_up → locomotion` | ✅ 已验证（Action/Probe/rqt/随机摔倒演示） |
| 3 个随机摔倒场景的 keyframe 站立演示 | ✅ 3/3 公开视频；8 个补充样本也成功（11/11） |
| Webots R2025a 基础适配（headless；RL stand-up） | ✅ smoke：3 控制器 active、PASSIVE→StandUp→RL locomotion、gz −1.0/err 0.174 rad；其余未验收 |
| G1 29-DoF 人形（v0.0.8 PASSIVE-only，MuJoCo） | ✅ passive smoke：3 控制器 active、29 关节/IMU 有数据；无策略/行走，PASSIVE 下会倒地；仅 29-DoF，eth4 接口 |
| 自动摔倒恢复（IMU 重力阈值 + 阻尼 + stand_up） | ✅ 强制阈值环测试；真实物理摔倒未验收 |
| 物理摔倒（非 keyframe）、任意极端姿态、楼梯/高台、真机 | ⚠️ 未验收（见 [todo.md](../todo.md)） |
| `unitree_guide_controller` FSM（独立控制器，含 FIXEDSTAND/TROTTING） | ✅ 保留；键盘/PTP 回归见 [tests/README.md](../tests/README.md) |
| OCS2 控制器 | ⚠️ 可选模块，本机依赖未装/未验收 |
| AS2-W 16-DOF 轮足 | ⚠️ 仅导入官方 URDF/STL，集成待办（todo.md §5） |
| 多技能 FSM（爬楼/高台/盲走等） | ⚠️ 未接入；当前只有 `rl` / `stand` 槽位绑定 |
| TROTTING 大步/长时输入、长时间耐久 | ⚠️ guide 已知限制，见 todo.md |
| 真实 Go2 / 其他机型 | ⚠️ 未验证 |

## 6. 相关文档

- [quickstart.md](quickstart.md) — 安装、启动、rqt、guide、随机演示
- [build_test.md](build_test.md) — 构建、测试、验证
- [../hardwares/README.md](../hardwares/README.md) — 硬件接口机制与非话题通信
- [state_machine/README.md](state_machine/README.md) — RL 状态机
- [../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md) — Webots 仿真适配
- [../descriptions/unitree/g1_description/README.md](../descriptions/unitree/g1_description/README.md) — G1 29-DoF passive-only 接入
- [../controllers/README.md](../controllers/README.md) — 控制器索引
- [../todo.md](../todo.md) — 全部未验收项/风险
