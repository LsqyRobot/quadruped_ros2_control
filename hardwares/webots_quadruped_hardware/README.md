# webots_quadruped_hardware — Webots 中的 Go2 `ros2_control` 硬件插件

把 **Webots R2025a** 的 Go2 机器人模型接到本仓库的 `rl_quadruped_controller` / `unitree_guide_controller`。
与 `hardware_unitree_sdk2` 暴露**同名**的 joint/IMU 接口，所以控制器、rqt、StandUp Action 和状态机
都不用改；区别只是传输从 Unitree SDK2/CycloneDDS 换成了 Webots C API。

> 状态（2026-12-27，`v0.0.7` 迭代）：**基础适配已在 WSL2 + Webots R2025a 跑通**——headless 启动、
> 3 个控制器 active、从 PASSIVE 调 StandUp Action 成功并进入 `RL locomotion`（见 §6）。
> 这是 smoke 级验证，不是替代 MuJoCo/真机的完整验收，限制见 §7。
>
> 原理（controller_manager 如何加载 hardware、为什么不用 ROS 话题）先看
> [../README.md](../README.md)；MuJoCo/真机路径见
> [../hardware_unitree_sdk2/README.md](../hardware_unitree_sdk2/README.md)。

## 1. 它如何接进 Webots

```text
Webots（本机 GUI/headless，R2025a）
  └─ Robot "go2"（PROTO Go2.proto，controller="<extern>", basicTimeStep=2 ms）
       └─ webots-controller（external controller 进程，--protocol=ipc）
            └─ webots_ros2_driver / WebotsNode  ← robot_description (WEBOTS=true URDF)
                 └─ webots_ros2_control::Ros2Control 插件（<webots> 标签声明）
                      ├─ 读取 <ros2_control>，pluginlib 加载 webots_quadruped_hardware/WebotsGo2System
                      ├─ 内嵌 controller_manager（update_rate=500）
                      └─ 控制器 / broadcasters（spawner 加载）
                           └─ 控制器通过 state/command interface 读写 WebotsGo2System
```

- **没有 ROS 话题在 controller ↔ hardware 之间**：`WebotsGo2System` 直接调用 Webots C API。
- **controller_manager 在 Webots driver 进程内**（由 `webots_ros2_control` 创建），不像 MuJoCo
  路径那样由单独的 `ros2_control_node` 承载；`/controller_manager` 的 spawner 用法相同。
- `webots_ros2_control::Ros2Control` 用自带 loader 加载
  `webots_ros2_control::Ros2ControlSystemInterface` 子类，所以硬件插件必须继承它（而不是直接
  继承 `SystemInterface`）；见 `WebotsGo2System.hpp`。
- 不启动 `Ros2Supervisor`、不使用 `/clock`：`use_sim_time=false`，Webots 跑 realtime；controller
  的周期用 `webots_ros2_control` 传入的固定 2 ms dt。**这不是仿真时间与 ROS 时间严格同步**，
  长时间/低速实时的实验需注意（见 §7）。

## 2. 文件

| 文件 | 作用 |
|---|---|
| `include/webots_quadruped_hardware/WebotsGo2System.hpp` / `src/WebotsGo2System.cpp` | `SystemInterface` 实现：Webots 设备查找、torque PD、有限差分速度、IMU 合成 |
| `webots_quadruped_hardware.xml` | pluginlib：`webots_quadruped_hardware/WebotsGo2System`，base `webots_ros2_control::Ros2ControlSystemInterface` |
| `launch/webots.launch.py` | 一键启动 Webots + external driver + broadcasters + RL controller；生成运行时 URDF/PROTO/world |
| `protos/Go2.proto.template` | 由 Go2 URDF 用 `webots_ros2_importer` 生成并加 3 个 IMU 设备；`@GO2_MESH_DIR@` 启动时替换 |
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
- 已执行 `bash scripts/build.sh`（当前 **11** 个包，包含本包）；`source scripts/env.sh`。
- 仅支持 **Linux 本机 Webots**（WSL2 内的 Linux 版 Webots，`--protocol=ipc`）。Windows 侧
  Webots + `webots_ros2_driver` 的 TCP 模式没有适配/验证。

## 4. 启动

```bash
source scripts/env.sh

# headless（本机已验证；WSL2 需 WSLg/可用的 DISPLAY，launch 会回退 :0）
ros2 launch webots_quadruped_hardware webots.launch.py gui:=false

# 另开终端（同 ROS_DOMAIN_ID，默认 0）：
bash scripts/run_rqt_control.sh
# 或直接发 StandUp Action：
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `controller` | `rl_quadruped_controller` | 启动后 spawn 的 controller；空字符串 = 只起硬件+broadcasters；也可试 `unitree_guide_controller`（未验证） |
| `gui` | `false` | `true` 时显示 Webots 窗口（未做完整验证）；`false` 用 `--no-rendering` |
| `mode` | `realtime` | Webots `--mode`（realtime/fast/pause） |
| `webots_bin` | 自动发现 | Webots 可执行文件 |
| `runtime_dir` | `/tmp/quadruped_webots_go2` | 生成的 URDF/PROTO/world 存放目录（单实例） |

launch 做三件事：① 用 `xacro robot.xacro WEBOTS:=true` 生成 URDF，替换 PROTO 中的
`@GO2_MESH_DIR@` 并把 world 复制到 `runtime_dir`；② 启动 Webots（`--batch`、可选
`--no-rendering`）与 `webots-controller --robot-name=go2 --protocol=ipc ros2 ...`（参数含
`robot_description` 与 `robot_control.yaml`）；③ 约 3 s 后依次 spawn `joint_state_broadcaster`、
`imu_sensor_broadcaster`、目标 controller。

> 不要同时运行 MuJoCo 栈或另一份 Webots 栈：两者默认 ROS_DOMAIN_ID 都是 0；Webots 单实例
> 使用端口 1234/`runtime_dir`。结束时用 `Ctrl+C`；若残留，确认进程后
> `pkill -f 'webots_quadruped_hardware webots.launch.py'`、`pkill -f webots_ros2_driver/driver`、
> `pkill -f '/usr/local/webots/bin/webots-bin'`。

## 5. 接口与实现

| 类别 | 接口 | 实现 |
|---|---|---|
| command（每关节） | `position`, `velocity`, `effort`, `kp`, `kd` | `write()` 计算 `tau = effort + kp*(q_des−q) + kd*(dq_des−dq)`，用 `wb_motor_set_torque()` 下发；按 `wb_motor_get_max_torque()` 钳位（避免 Webots 超限 warning） |
| state（每关节） | `position`, `velocity`, `effort` | position sensor 读 q；速度用 `wb_robot_get_time()` 对 q 有限差分（Webots `wb_motor_get_velocity` 是目标速度，不能当实际速度）；effort 用 `wb_motor_get_torque_feedback()` |
| sensor `imu_sensor` | 10 个 orientation/angular_velocity/linear_acceleration 字段 | 由 trunk Solid 内的 `InertialUnit("imu_inertial")`、`Gyro("imu_gyro")`、`Accelerometer("imu_accel")` 合成；quaternion API 返回 x,y,z,w，按接口名重排为 w,x,y,z |
| 未提供 | `foot_force`、`odometer` | Webots 原型没有加 touch/GPS；当前 RL/guide 控制器只 claim joint + IMU，故不影响；要接需扩展 PROTO 和插件 |

- 关节名按 `<joint name>` 查找 Webots `RotationalMotor`（PROTO 中 motor 名 = joint 名）；顺序与
  `hardware_unitree_sdk2` 一样是 FL, FR, RL, RR，按名字映射到 Webots 设备，不依赖内部数组顺序。
- 初始化时先以 `kp=40, kd=2` 保持初始姿态，等控制器 claim 后由控制器每个周期覆盖命令；避免
  spawner 启动前机器人直接瘫倒。此保持值是经验值，**不等于**硬件/训练中的增益。
- 没有通信超时/健康检查；Webots 与 driver 断开时的行为未系统测试。`read()` 始终 OK。
- 代码里用固定的 2 ms 步长（`basicTimeStep 2`）和 `update_rate: 500` 对齐；`wb_robot_get_time()`
  做差分，`use_sim_time=false`。

## 6. 已验证结果（2026-12-27，WSL2 + Webots R2025a，headless）

复现（自动 smoke：启动 → 等 StandUp action server → 发 Action → 检查 SUCCEEDED → 清理）：

```bash
bash scripts/run_webots_smoke.sh
# 日志：build/webots_smoke/webots_launch.log 与 standup_action.log
```

等价的手动步骤：

```bash
source scripts/env.sh
ros2 launch webots_quadruped_hardware webots.launch.py gui:=false
# 等 controller active 后另开终端：
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

实测摘要（2026-12-27；自动 smoke 也复跑成功）：

- `WebotsGo2System initialized: 12 joints, imu=yes, basicTimeStep=2 ms`；hardware configure/activate 成功；
  `controller_manager.update_rate = 500`；`joint_state_broadcaster`、`imu_sensor_broadcaster`、
  `rl_quadruped_controller` 均 **active**。
- 从 **PASSIVE** 发 StandUp Action：`PASSIVE → FIXEDDOWN → RL stand_up → RL locomotion`；
  `Result: success=true`，`message="stand_up stable; main motion model (slot 'rl') active"`；
  交接时 `projected_gravity_z = -1.0`、`joint_error ≈ 0.174 rad`；`fsm_state=rl`、
  `rl_phase=locomotion`。
- 观察到的 `stand_up` phase 更新约 **422 Hz**（Webots realtime 下略低于 500）、inference **50 Hz**；
  无 Webots warning/error。
- 从 Action 开始到 success 的 **wall clock** 约 4.4 s（MuJoCo 参考约 3.7 s；Webots 本机跑得
  比实时稍慢，且 `use_sim_time=false`，所以 wall 时间不能直接与仿真时间/门限对比）。
- 构建：`bash scripts/build.sh` 11 packages finished；静态契约 17 passed（包含 Webots 插件/xacro/接口检查）。
- 自动 smoke：`bash scripts/run_webots_smoke.sh` → `PASS: Webots RL StandUp succeeded`
  （本次复跑 joint_error≈0.175 rad；结果以实际运行日志为准）。

**这只是一次 smoke 验证**：没有测步行速度指令、摔倒恢复、随机摔倒 keyframe、guide 控制器、
GUI 模式、不同地面/摩擦、长时间稳定性或与 MuJoCo 的数值一致性。

## 7. 已知限制与后续

- **仅 RL stand-up smoke**：`unitree_guide_controller` 尚未在 Webots 跑通；速度指令（`/control_input`
  lx/ly/rx）、自动摔倒恢复、随机摔倒演示、StandUp cancel 尚未在 Webots 验证。
- **只测 headless**：`gui:=true` 的 WSLg Webots 窗口未完整验证；Windows 侧 Webots/TCP 未适配。
- **无 `/clock` / 仿真时间同步**：`use_sim_time=false`，控制器时间来自 wall clock；Webots fast 模式
  或比实时慢时 FSM/门限的 wall 时间与仿真时间可能偏离。需要可复现长时运行时，应接
  `Ros2Supervisor` 发 `/clock` 或把控制周期/时间基准改成仿真时间。
- **模型/物理仅基础**：`Go2.proto` 来自 URDF 转换（CAD mesh、简化碰撞体、maxTorque 来自 URDF），
  Webots 的电机/接触模型与 MuJoCo/真机不同；`tau = ...` PD 是“用电机执行关节力矩”，不是复现
  Unitree 的电机模型。初始高度/姿态、地面摩擦、碰撞近似都未调参；不代表真实 go2 动力学。
- **接口子集**：只导出 12 关节 + IMU；无 foot_force/odometer/相机/激光；无位置/速度/力矩的
  Webots PID 直接映射（全用 torque PD）；`kp/kd` 是自定义 command interface。
- **控制性能**：2 ms 步长 + 500 Hz 控制，本机实测约 400–422 updates/s（低于 500），CPU 占用
  未分析；`mode:=fast`、Webots 渲染、多实例未测。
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
