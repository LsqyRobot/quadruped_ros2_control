# webots_quadruped_hardware — Webots 中的 Go2 `ros2_control` 硬件插件

把 **Webots R2025a** 的 Go2 机器人模型接到本仓库的 `rl_quadruped_controller` / `unitree_guide_controller`。
与 `hardware_unitree_sdk2` 暴露**同名**的 joint/IMU 接口，所以控制器、rqt、StandUp Action 和状态机
都不用改；区别只是传输从 Unitree SDK2/CycloneDDS 换成了 Webots C API。

> **walk_natural 当前权重 v13（2026-12-29 替换）**：Webots 8 s smoke **PASS**：StandUp 成功、
> `vx=0.5` 8 s body_x **1.523 m**（默认 sim time；墙钟回退 1.598 m）、停止后仍 rl/locomotion。
> v13 在 MuJoCo 6 s 2.018 m。以下 0.546 m、PS5 等是**旧权重**历史结果；当前 v13 的 PS5 控制视频见
> [validation/v0.0.10](../../docs/validation/v0.0.10/README.md)。低命令（v13，切换前 wall：
> vx=0.2 后退、vx=0.3 仅 0.125 m/6 s）未验收。
>
> **时间源（v0.0.10）**：`webots.launch.py` 默认 `use_sim_time:=true`：world 追加
> `Ros2Supervisor`，启动 `ros2_supervisor.py` 发布 `/clock`；`use_sim_time:=false` 回退墙钟。
> `WEBOTS_USE_SIM_TIME=false` 可让 smoke / PS5 wrapper 走墙钟回退。
>
> 状态（2026-12-28，`v0.0.9`）：**真正接入 Webots**。修复了 URDF→PROTO 把 `Physics` 放在 `trunk`
> 子 Solid、顶层 Robot 没有 Physics 导致 base 被 Webots 固定在静态环境的问题（旧版只会动腿，
> 机器人不倒地也不前进）。现在 Robot 自身是 6.921 kg 物理刚体；headless smoke 验证了
> PASSIVE→StandUp→RL locomotion、`vx=0.5` 前进 0.546 m、零指令停、PS5 L2+X 站立/趴下；
> 另有 GPS odometer 与 GUI 验证（窗口截图确认 Go2 可见、follow 居中；见 §6；旧 Viewpoint 背对
> 原点所以 3D 区只有天空，v0.0.9 已修）。仍是 smoke 级验证，不是 MuJoCo/真机等价验收；
> 限制见 §7。
>
> 原理（controller_manager 如何加载 hardware、为什么不用 ROS 话题）先看
> [../README.md](../README.md)；MuJoCo/真机路径见
> [../hardware_unitree_sdk2/README.md](../hardware_unitree_sdk2/README.md)。

## 1. 它如何接进 Webots

```text
Webots（本机 GUI/headless，R2025a）
  └─ Robot "go2"（PROTO Go2.proto，controller="<extern>", basicTimeStep=2 ms）
       ├─ 自身就是 trunk 物理体：boundingObject + Physics（mass 6.921 kg）
       ├─ 12 个 HingeJoint（各带 RotationalMotor + PositionSensor）
       ├─ InertialUnit / Gyro / Accelerometer + GPS "odometer"
       └─ webots-controller（external controller 进程，--protocol=ipc）
            └─ webots_ros2_driver / WebotsNode  ← robot_description (WEBOTS=true URDF)
                 └─ webots_ros2_control::Ros2Control 插件（<webots> 标签声明）
                      ├─ 读取 <ros2_control>，pluginlib 加载 webots_quadruped_hardware/WebotsGo2System
                      ├─ 内嵌 controller_manager（update_rate=500）
                      └─ 控制器 / broadcasters（spawner 加载）
                           └─ 控制器通过 state/command interface 读写 WebotsGo2System
```

> **关键物理结构**：Webots 规定“有 Physics 的 Solid 如果没有任何带 Physics 的祖先 Solid，
> 就会被固定在静态环境”。`Go2.proto.template` 现在是 **Robot 自身带 Physics**，原
> `trunk Solid` 外壳已删掉，IMU/GPS/关节直接挂在 Robot 下；否则机器人只会在原地动腿。
> 同时，`Gyro`/`Accelerometer`/`RotationalMotor` 的父 Solid 必须有 Physics，否则会报
> “parent Solid has no Physics” 且 `wb_motor_enable_torque_feedback` 失败。改 PROTO 时不要
> 套回一个无 Physics 的 `trunk Solid`。

- **没有 ROS 话题在 controller ↔ hardware 之间**：`WebotsGo2System` 直接调用 Webots C API。
- **controller_manager 在 Webots driver 进程内**（由 `webots_ros2_control` 创建），不像 MuJoCo
  路径那样由单独的 `ros2_control_node` 承载；`/controller_manager` 的 spawner 用法相同。
- `webots_ros2_control::Ros2Control` 用自带 loader 加载
  `webots_ros2_control::Ros2ControlSystemInterface` 子类，所以硬件插件必须继承它（而不是直接
  继承 `SystemInterface`）；见 `WebotsGo2System.hpp`。
- **时间源（v0.0.10 默认 `/clock` 仿真时间）**：`webots.launch.py` 向 runtime world 追加
  `Ros2Supervisor`，启动 `webots_ros2_driver/ros2_supervisor.py`（`/Ros2Supervisor/clock`→`/clock`），
  并给 driver 传 `use_sim_time:=true`；controller_manager 随 node options 也使用仿真时间。
  `use_sim_time:=false` 时不加 supervisor、不订阅 `/clock`，回退墙钟。`webots_ros2_control::Ros2Control`
  仍用 `wb_robot_get_time()` 判定每 2 ms 的 500 Hz 更新；v0.0.10 起 `PolicyState` 的 50 Hz 采样由
  controller 时间戳（500 Hz tick）驱动（不再有 sampler 线程），StandUp feedback 也用
  `rclcpp::Time`；FSM dwell/gate/fall 的 tick 计数随仿真时间。PS5 node 的 UDP 超时、探针/脚本的
  等待窗口仍墙钟（见 §7）。

## 2. 文件

| 文件 | 作用 |
|---|---|
| `include/webots_quadruped_hardware/WebotsGo2System.hpp` / `src/WebotsGo2System.cpp` | `SystemInterface` 实现：Webots 设备查找、torque PD、有限差分速度、IMU 合成、GPS odometer |
| `webots_quadruped_hardware.xml` | pluginlib：`webots_quadruped_hardware/WebotsGo2System`，base `webots_ros2_control::Ros2ControlSystemInterface` |
| `launch/webots.launch.py` | 一键启动 Webots + external driver + broadcasters + RL controller；生成运行时 URDF/PROTO/world；`odometer_log`（默认 false）可开 GPS 位姿 debug；spawner 用较长超时抗 WSL2 FastDDS 慢发现 |
| `../../scripts/run_webots.sh` | 一条命令起 Webots RL 栈：默认 GUI；`--headless` / `--odometer-log`；透传 launch 参数 |
| `../../scripts/run_webots_smoke.sh` + `../../scripts/tools/webots_control_probe.py` | 自动 headless smoke：StandUp + `vx=0.5` 8 s 位移检查（旧权重 3 s PASS 0.546 m；当前 v13 8 s PASS 1.523 m；读 odometer/IMU/fsm_state） |
| `protos/Go2.proto.template` | 由 Go2 URDF 转换，加 3 个 IMU 设备 + GPS `odometer`；Robot 自身为物理体（bounds/physics 从 trunk 移到 Robot、trunk Solid 外壳拆掉）；`@GO2_MESH_DIR@` 启动时替换 |
| `worlds/go2_webots.wbt` | 最小平面世界（2 ms 步长、地板、灯光、Go2 实例） |
| `../../descriptions/unitree/go2_description/xacro/webots_control.xacro` | `<ros2_control name="WebotsGo2System">` + `<webots><plugin type="webots_ros2_control::Ros2Control"/></webots>` |

`robot.xacro` 新增 `WEBOTS` 参数（默认 false）：默认仍 include `ros2_control.xacro`（MuJoCo/真机
路径）；`WEBOTS=true` 时 include `webots_control.xacro`。两种路径的接口名相同，静态契约测试
（`tests/test_static_config.py`）会检查。

## 3. 前置条件

- **Webots R2025a 已安装**：本机为 `/usr/local/webots/webots`（`webots --version` 输出 R2025a）；
  `PATH` 中没有 `webots` 时 launch 会默认找 `/usr/local/webots/webots`，也可用
  `webots_bin:=/path/to/webots` 指定。Webots 不在 ROS apt 源里，需要按官方方式安装。
- ROS 2 Humble + `webots_ros2_control` / `webots_ros2_driver`（2025.0.0，与 Webots R2025a 配套）：
  `scripts/setup_env.sh` 现在会安装 `ros-humble-webots-ros2-control` 和
  `ros-humble-webots-ros2-driver`；已有环境可手动 `sudo apt-get install -y` 这两个包。
- 已执行 `bash scripts/build.sh`（当前 **12** 个包，包含本包）；`source scripts/env.sh`。
- 仅支持 **Linux 本机 Webots**（WSL2 内的 Linux 版 Webots，`--protocol=ipc`）。Windows 侧
  Webots + `webots_ros2_driver` 的 TCP 模式没有适配/验证。

## 4. 启动

```bash
source scripts/env.sh

# 推荐：一键启动（默认 GUI；--headless 用 --no-rendering）
bash scripts/run_webots.sh
bash scripts/run_webots.sh --headless

# 等价手动启动（launch 默认 gui:=false）
ros2 launch webots_quadruped_hardware webots.launch.py gui:=false

# 另开终端（同 ROS_DOMAIN_ID，默认 0）：
bash scripts/run_rqt_control.sh
# 或直接发 StandUp Action：
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback

# PS5：自动起 Webots（默认 GUI 窗口）+ HID 桥 + WSL node；--webots-headless 无窗口
bash scripts/run_ps5_joystick.sh --webots
bash scripts/run_ps5_joystick.sh --webots --webots-headless
bash scripts/run_webots_smoke.sh          # headless StandUp + vx 前进/停止
```

常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `controller` | `rl_quadruped_controller` | 启动后 spawn 的 controller；空字符串 = 只起硬件+broadcasters；也可试 `unitree_guide_controller`（未验证） |
| `gui` | `false` | `true` 时显示 Webots 窗口（未做完整验证）；`false` 用 `--no-rendering` |
| `mode` | `realtime` | Webots `--mode`（realtime/fast/pause） |
| `webots_bin` | 自动发现 | Webots 可执行文件 |
| `runtime_dir` | `/tmp/quadruped_webots_go2` | 生成的 URDF/PROTO/world 存放目录（单实例） |
| `odometer_log` | `false` | 以 DEBUG 级别 1 Hz 打印 Webots GPS odometer（`--odometer-log` / smoke 使用） |

launch 做三件事：① 用 `xacro robot.xacro WEBOTS:=true` 生成 URDF，替换 PROTO 中的
`@GO2_MESH_DIR@` 并把 world 复制到 `runtime_dir`；② 启动 Webots（`--batch`、可选
`--no-rendering`）与 `webots-controller --robot-name=go2 --protocol=ipc ros2 ...`（参数含
`robot_description` 与 `robot_control.yaml`）；③ 约 3 s 后依次 spawn `joint_state_broadcaster`、
`imu_sensor_broadcaster`、目标 controller。

> 不要同时运行 MuJoCo 栈或另一份 Webots 栈：两者默认 ROS_DOMAIN_ID 都是 0；Webots 单实例
> 使用端口 1234/`runtime_dir`。结束时用 `Ctrl+C`；若残留，确认进程后
> `pkill -f 'webots_quadruped_hardware webots.launch.py'`、`pkill -f webots_ros2_driver/driver`、
> `pkill -f '/usr/local/webots/bin/webots-bin'`。
>
> **spawner 超时**：WSL2 FastDDS 发现偶发很慢（曾一次 30 s 还没响应）；launch 现在给 spawner
> `--controller-manager-timeout 120 --service-call-timeout 60 --switch-timeout 30`，smoke 等待
> StandUp Action 最长 180 s。卡住时看 launch 日志、并清理残留 `/dev/shm/fastrtps_*`/旧进程。

## 5. 接口与实现

| 类别 | 接口 | 实现 |
|---|---|---|
| command（每关节） | `position`, `velocity`, `effort`, `kp`, `kd` | `write()` 计算 `tau = effort + kp*(q_des−q) + kd*(dq_des−dq)`，用 `wb_motor_set_torque()` 下发；按 `wb_motor_get_max_torque()` 钳位（避免 Webots 超限 warning） |
| state（每关节） | `position`, `velocity`, `effort` | position sensor 读 q；速度用 `wb_robot_get_time()` 对 q 有限差分（Webots `wb_motor_get_velocity` 是目标速度，不能当实际速度）；effort 用 `wb_motor_get_torque_feedback()` |
| sensor `imu_sensor` | 10 个 orientation/angular_velocity/linear_acceleration 字段 | 由 trunk Solid 内的 `InertialUnit("imu_inertial")`、`Gyro("imu_gyro")`、`Accelerometer("imu_accel")` 合成；quaternion API 返回 x,y,z,w，按接口名重排为 w,x,y,z |
| sensor `odometer` | `position.x/y/z`、`velocity.x/y/z`（world frame，m / m·s⁻¹） | Robot 上的 `GPS { name "odometer" }`；位置为世界系绝对坐标，速度用 `wb_robot_get_time()` 位置差分；与 MuJoCo odometer 同名 |
| 未提供 | `foot_force`、相机、激光 | Webots 原型没有加 touch/camera/lidar；当前 RL/guide 控制器只 claim joint + IMU，故不影响 |

- 关节名按 `<joint name>` 查找 Webots `RotationalMotor`（PROTO 中 motor 名 = joint 名）；顺序与
  `hardware_unitree_sdk2` 一样是 FL, FR, RL, RR，按名字映射到 Webots 设备，不依赖内部数组顺序。
- 初始化时先以 `kp=40, kd=2` 保持初始姿态，等控制器 claim 后由控制器每个周期覆盖命令；避免
  spawner 启动前机器人直接瘫倒。此保持值是经验值，**不等于**硬件/训练中的增益。
- 没有通信超时/健康检查；Webots 与 driver 断开时的行为未系统测试。`read()` 始终 OK。
- **base 必须自由**：顶层 Robot 没有 Physics 时，任何带 Physics 的子 Solid（旧 `trunk Solid`）会被
  Webots 钉在静态环境里——症状是腿在动、odometer 静止、`vx` 无位移。现在 Robot 自己就是物理体。
- 代码里用固定的 2 ms 步长（`basicTimeStep 2`）和 `update_rate: 500` 对齐；`wb_robot_get_time()`
  做差分；数据时间戳随 driver/controller_manager 的 `use_sim_time`（默认 true=Webots 仿真时间，
  false=墙钟）。

## 6. 已验证结果（2026-12-28，WSL2 + Webots R2025a）

复现：

```bash
bash scripts/run_webots_smoke.sh
# 日志：build/webots_smoke/webots_launch.log / standup_action.log / walk_probe.log
grep -E 'odometer:|done|StandUp action succeeded' build/webots_smoke/webots_launch.log | tail
```

smoke 流程：headless 启动（`gui:=false odometer_log:=true`）→ 等 StandUp Action server →
PASSIVE 发 StandUp Action → 检查 SUCCEEDED → `webots_control_probe.py` 发 `vx=0.5` 8 s →
回零 1.5 s → 用 IMU yaw 投影 world odometer 检查 body +x 位移与 `rl/locomotion` 状态 → 清理。

**当前 v13（2026-12-29，默认仿真时间）**：`run_webots_smoke.sh`（walk 8 s wall 窗口）→ PASS，
StandUp 成功、`body_x=1.523 m`、`dist=1.523 m`。日志 `Time source: simulation
(controller_manager use_sim_time=true)`；policy 统计 updates/sampled/inference =
500/50/50 Hz（按仿真秒；日志时间间隔约 2.5 s → sim 0.8× 实时）。低命令（v13，切换前 wall）：
vx=0.4 0.737 m/6 s、vx=0.3 0.125 m/6 s、vx=0.2 后退；未验收。
**墙钟回退**（`WEBOTS_USE_SIM_TIME=false`）：PASS，`Time source: wall`，`body_x=1.598 m`；
updates≈382–413 Hz wall，sampled/inference≈50 Hz wall；切换前同一 v13 wall smoke 1.677 m。
视频：[validation/v0.0.10](../../docs/validation/v0.0.10/README.md)；视频是在切换默认时间源前
（wall 模式）录制的 v13 演示。

实测摘要（**以下为旧权重结果，已被 v13 替换**）：

- `run_webots_smoke.sh` → `PASS: Webots RL StandUp + /control_input vx walk + stop succeeded`；
  `WebotsGo2System initialized: 12 joints, imu=yes, odometer=yes`；3 控制器 active；无 Webots
  warning。StandUp `success=True`，`Stand-up stable gravity_z=-0.999`，`joint_error≈0.09 rad`。
- `vx=0.5` 3 s：body-frame 前进 **0.546 m**（odometer world 位移经 IMU yaw 投影），停止后仍在
  `fsm_state=rl / rl_phase=locomotion`；odometer z≈0.34 m（站立）→ PASSIVE 倒地时 ≈0.05 m。
- **base 物理修复验证**：修复前 PASSIVE 8 s odometer z 恒 0.350、`vx=0.5` 6 s 位移 0，但关节速度
  明显变化；修复后 PASSIVE 倒地到 z≈0.058，StandUp 后能起立并前进。
- **PS5 L2+X 状态相关切换（Webots，真 node + 合成 UDP）**：PASSIVE L2+X → StandUp success →
  RL locomotion → L2+X → FIXEDDOWN → L2+X → 再次 StandUp success → RL locomotion → L2+O →
  PASSIVE；全通过。`run_ps5_joystick.sh --webots` 自动起 Webots 栈 + 真 bridge + node 并 Ctrl+C
  清理通过（无残留 WSL/Windows bridge 进程）。
- `gui:=true`：3 控制器 active、StandUp Action server ready、无错误；窗口截图确认 **Go2 可见**
  （旧 `Viewpoint` 背对原点导致 3D 区只有天空，现朝向 Go2 + `follow "go2"`，PASSIVE 倒地/StandUp
  站起都居中显示；未逐项点测 GUI 行走）；
  `controller:=unitree_guide_controller`：`Configured and activated`（只是加载，未做运动验收）。
- `odometer_log:=true`：PASSIVE 初始 z .350→倒地 .047–.058；站立后 .33–.35；`vx` 前进时 x/y 连续变化。

**这仍是 smoke 级验证**：`vy`、`rz`、摔倒恢复、随机摔倒 keyframe、cancel、`mode:=fast`、长时
稳定性、不同地面/摩擦、与 MuJoCo 数值一致性未验证。

## 7. 已知限制与后续

- **已验证范围**：RL StandUp、`/control_input` 的 vx 前进 + 零指令停止、PS5 L2+X 站立/趴下；
  `unitree_guide_controller` 可加载 active（未运动验收）。**未验证**：vy/rz、自动摔倒恢复、随机
  摔倒演示、StandUp cancel/abort、`mode:=fast`、长时稳定性。
- **GUI**：`gui:=true` 在 WSLg 启动通过（3 控制器 active / Action server ready），但没有逐项
  点测窗口内行走；Windows 侧 Webots/TCP 未适配。
- **时间源**：默认 `use_sim_time:=true`（Webots `/clock` 仿真时间），已通过 8 s smoke
  （500/50/50 Hz sim）和 PS5 L2+X 全流程；`use_sim_time:=false` 墙钟回退已通过 smoke
  （updates≈382–413 Hz wall、sampled/inference≈50 Hz wall）。**未复测**：`mode:=fast`、fall
  recovery、StandUp cancel、`unitree_guide_controller` 在 sim time 下；低命令数值是切换前的
  wall 结果；PS5 node 的 UDP 超时和探针等待窗口仍墙钟。MuJoCo 默认墙钟；如需 sim time 需外部
  `/clock`（launch 参数已预留）。
- **模型/物理仅基础**：`Go2.proto` 来自 URDF 转换（CAD mesh、简化碰撞体、maxTorque 来自 URDF），
  Webots 的电机/接触模型与 MuJoCo/真机不同；`tau = ...` PD 是“用电机执行关节力矩”，不是复现
  Unitree 的电机模型。初始高度/姿态、地面摩擦、碰撞近似都未调参；不代表真实 go2 动力学。
- **接口子集**：只导出 12 关节 + IMU + GPS `odometer`（世界系位置、差分速度）；无 foot_force/
  相机/激光；无位置/速度/力矩的 Webots PID 直接映射（全用 torque PD）；`kp/kd` 是自定义 command interface。
- **物理参数仍未校准**：`Go2.proto` 来自 URDF，calf `maxTorque 35.55` 与训练配置 45.43 不一致；
  摩擦/接触、质量分布未与 MuJoCo/真机对齐；初始 kp=40/kd=2 是经验保持值。**当前 v13** 在
  Webots 8 s smoke 通过（1.523 m），但低命令 v13 中 vx=0.3 仅 0.125 m/6 s、vx=0.2 后退；
  v11 时提高 calf torque 45.43 / inference 40 Hz 的临时试验无效且已还原。
- **控制性能**：2 ms 步长 + 500 Hz 控制；默认 sim time 下统计 500 updates/sim-s（wall 上仍受
  Webots 0.7–0.8× 实时倍率影响，约 400 updates/wall-s）；wall 回退时 382–413 updates/s。CPU 占用
  未分析；`mode:=fast`、多实例、长期 GUI 渲染未测（`gui:=true` 仅验证启动）。
- **无自动化门禁**：只有静态 contract 测试 + 本次手工 smoke；没有 pytest/gtest/CI 覆盖 Webots 运行；
  Webots/`webots_ros2_*` 版本未锁；Webots 本身不由 setup_env 自动安装。
- **安全**：仿真里没有急停/看门狗；与真机/安全无关。Webots 的“站立成功”不能当作真机验收。
- 待办清单见 [../../todo.md](../../todo.md) 的 Webots 小节。

## 8. 相关文件

- [../README.md](../README.md) — hardware 层总览、非话题通信与新增硬件 checklist
- [../hardware_unitree_sdk2/README.md](../hardware_unitree_sdk2/README.md) — MuJoCo/真机的
  `HardwareUnitree` 插件（当前主要验证路径）
- [../../docs/quickstart.md](../../docs/quickstart.md) · [../../docs/troubleshooting.md](../../docs/troubleshooting.md)
- [../../docs/README.md](../../docs/README.md) — 文档索引
- [../../todo.md](../../todo.md) — 未验收项；[../../tests/README.md](../../tests/README.md) — 测试说明
