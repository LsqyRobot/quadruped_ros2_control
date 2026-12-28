# Webots 仿真接入（R2025a，v0.0.9：base 物理修复 + 行走验证）

> **当前权重提示（2026-12-29）**：`walk_natural` 已整体替换为 **v13**（旧权重不保留）。
> v13 在 MuJoCo 6 s 前进 2.018 m；在 Webots `run_webots_smoke.sh` **PASS**：StandUp 成功、
> `vx=0.5` 8 s body_x **1.677 m**、停止后仍 `rl/locomotion`。下方 0.546 m 等 Webots 记录是
> **旧权重**的历史结果；当前 v13 的 **PS5 控制视频**见
> [validation/v0.0.10](validation/v0.0.10/README.md)。低命令（v13）：vx=0.4 为 0.737 m/6 s、
> vx=0.3 为 0.125 m/6 s、vx=0.2 为 −0.306 m/6 s（后退）；低命令未验收，当前用 vx=0.5 验收/演示。
>
> [![Webots PS5 控制演示](validation/v0.0.10/webots_ps5_control_preview.gif)](validation/v0.0.10/webots_ps5_control_demo.mp4)

> 入口指南。机制细节、实现、参数、验证结果与完整限制在
> [../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md)；
> 硬件层与 MuJoCo/真机路径的关系见 [../hardwares/README.md](../hardwares/README.md) §3.5。

## 1. 当前状态

**v0.0.9 修复了 Webots 此前“看似能跑、其实没接进去”的关键问题**：URDF 转换出的
`Go2.proto` 把 `Physics` 放在 `trunk` 子 Solid，而顶层 `Robot` 没有 `Physics`。Webots
会把这样的 `trunk` **固定在静态环境**（ODE fixed joint）——控制器、IMU、关节都能动，但机器人
本体不会倒下也不会移动。现在 `Robot` 本身是 6.921 kg 的物理刚体（`boundingObject` +
`physics` 在 Robot 上，原 `trunk Solid` 外壳已拆掉，IMU/GPS/关节直接成为 Robot 的子节点），
基座自由；`WebotsGo2System` 还会从 Robot 上的 `GPS { name "odometer" }` 读世界系位姿。

**实测（headless，WSL2 + Webots R2025a，2026-12-29）：**

- **旧权重**的 `scripts/run_webots_smoke.sh`：`PASSIVE → StandUp Action SUCCEEDED → RL locomotion`，
  随后用 `/control_input` 发 `vx=0.5` 3 s：body-frame 前进 **0.546 m**，松杆回零后仍在
  `rl/locomotion`；无 Webots/ROS warning。
- **当前 v13（2026-12-29）**：`run_webots_smoke.sh`（walk 窗口已改为 8 s）**PASS**：StandUp
  成功；`vx=0.5` 8 s `body_x=1.677 m`、`dist=1.677 m`，松杆后仍 `rl/locomotion`。低命令摸索：
  vx=0.4 为 0.737 m/6 s、vx=0.3 为 0.125 m/6 s、vx=0.2 为 −0.306 m/6 s（后退）；低命令未验收。
- **PS5 状态相关 L2+X 在 Webots**：当前 v13 的演示视频（StandUp→行走→FIXEDDOWN→再次 StandUp，
  L2+X / 左摇杆由脚本注入 PS5 node）见 [validation/v0.0.10](validation/v0.0.10/README.md)；
  旧权重还通过完整 L2+X → 起立 → RL locomotion → L2+X → FIXEDDOWN → 再起立 → `L2+O` → PASSIVE。
- `bash scripts/run_ps5_joystick.sh --webots`（自动起 Webots 栈（默认 GUI 窗口）+ 真实 DualSense
  HID 桥 + WSL node）启动/`Ctrl+C` 清理通过，无残留进程。`--webots` 默认 GUI；无窗口用
  `--webots-headless`（旧 `--webots-gui` 仍保留为别名）。注意：如果已有一个 headless Webots 栈在
  跑，`--webots` 会报错提示先 Ctrl+C，避免再次“无窗口＝什么也没加载”的误解。
- `gui:=true`（WSLg）启动通过：3 控制器 active、StandUp Action server ready、无报错；**用窗口截图
  确认 Go2 在 3D 视图里可见**——PASSIVE 时倒地可见，发 StandUp Action 后站起并 `follow "go2"`
  居中（**未逐项点测 GUI 行走**）。`controller:=unitree_guide_controller` 在 Webots 可
  `Configured and activated`（**只是加载/active，未做 guide 运动验收**）。
- 修复前对照：旧 proto 下 PASSIVE 时 odometer z 恒为 0.350 m、给 `vx=0.5` 6 s 位移为 0，
  但关节一直在动——就是“腿在动、机器人被钉住”的症状。
- **GUI 看不到 Go2 的第二个原因（v0.0.9 也修了）**：`go2_webots.wbt` 的 `Viewpoint` 朝向其实
  背对机器人（旧 orientation 让相机看向 -y，而 Go2 在原点）——窗口有菜单和场景树 `Go2 "go2"`，
  但 3D 区只有纯色天空。现在 Viewpoint 朝向原点并 `follow "go2"`，窗口截图确认 Go2 可见/居中。
  console 只显示 `go2 extern controller connected` 是正常的（没有额外的 robot stdout）。

仍**未做/未验收**：`vy`/`rz` 方向的速度指令；自动摔倒恢复、随机摔倒演示、StandUp cancel/abort、
`mode:=fast`、长时稳定性、不同地面/摩擦、与 MuJoCo 的数值等价性、真机。**Webots smoke ≠
MuJoCo/真机验收**。

**依赖**：Webots R2025a（本机 `/usr/local/webots/webots`，需单独安装）；`webots_ros2_control` /
`webots_ros2_driver` 2025.0.0（`scripts/setup_env.sh` 安装）。`scripts/build.sh` 构建 12 包
（含 `webots_quadruped_hardware`）。不要与 MuJoCo 栈同时运行（默认 `ROS_DOMAIN_ID=0`；Webots
单实例端口 1234）。

## 2. 快速启动

```bash
source scripts/env.sh

# 一键起 Webots + RL 栈（默认 GUI；--headless 用 --no-rendering）
bash scripts/run_webots.sh
bash scripts/run_webots.sh --headless
bash scripts/run_webots.sh --odometer-log   # 1 Hz 打 GPS 世界系位置/速度（调试）

# 另开终端（同 ROS_DOMAIN_ID，默认 0）：与 MuJoCo 用法完全相同
bash scripts/run_rqt_control.sh
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback

# PS5 手柄：自动起 Webots 栈（默认显示 Webots 窗口）+ Windows HID 桥 + WSL node
bash scripts/run_ps5_joystick.sh --webots
bash scripts/run_ps5_joystick.sh --webots --webots-headless   # 无窗口（remote/smoke）

# 自动 headless smoke：StandUp → vx=0.5 前进 → 零指令停 → 清理
bash scripts/run_webots_smoke.sh          # 日志 build/webots_smoke/
```

手动等价于 `ros2 launch webots_quadruped_hardware webots.launch.py gui:=true`（默认 `gui:=false`；
参数 `controller` / `mode` / `webots_bin` / `runtime_dir` / `odometer_log` 见包 README）。launch
会生成 `robot_description`（`WEBOTS=true`）、`Go2.proto`（mesh 路径）和 world 到
`/tmp/quadruped_webots_go2`，启动本机 Webots + `webots-controller --protocol=ipc`，约 3 s 后
依次 spawn `joint_state_broadcaster`、`imu_sensor_broadcaster`、RL controller。

> 启动期 FastDDS 发现偶发很慢：spawner 现在等 controller_manager 120 s、每次 service 调用
> 60 s（`--switch-timeout 30`），smoke 等 Action 最多 180 s。若仍卡住，看
> `build/webots_smoke/webots_launch.log`（或 `build/ps5_joystick/stack.log`）与
> [troubleshooting.md](troubleshooting.md) 的 Webots 小节。

## 3. 为什么不用改控制器/话题

- `webots_ros2_control::Ros2Control` 在 Webots external controller 进程内跑 controller_manager，
  用同一份 `robot_control.yaml`，加载 `webots_quadruped_hardware/WebotsGo2System`。
- `WebotsGo2System` 暴露同名 12 关节 command/state + `imu_sensor`，另有 **`odometer`**
  （`position.x/y/z`、`velocity.x/y/z`，来自 trunk 上 GPS 的世界系位置；速度是位置差分）。
  `read/write` 直接调 Webots C API（PositionSensor、Motor torque、InertialUnit/Gyro/Accelerometer、
  GPS），不经过 ROS 话题或 Unitree DDS。
- 因此 `rl_quadruped_controller`、rqt、StandUp Action、状态机、PS5 node 的 `fsm_state`
  控制都**完全复用**；`xacro/webots_control.xacro` 只在 `WEBOTS=true` 时替换 hardware 声明和
  `<webots>` 插件。
- **物理树约束**：传感器/关节（`Gyro`、`Accelerometer`、`RotationalMotor` 等）的父 Solid
  必须带 `Physics`，否则 Webots 报 “parent Solid has no Physics”，`wb_motor_enable_torque_feedback`
  会失败。现在它们都是顶层 `Robot`（带 Physics）的直接子节点；不要再包回一个无 Physics 的
  `trunk Solid`，也不要让顶层 Robot 没有 Physics（会把机器人钉死）。

## 4. 已知边界（详见包 README §7 与 todo.md §8）

- v13 已通过 Webots 的 **StandUp + vx=0.5 前进/停止**（8 s smoke）；旧权重也验证过
  **PS5 L2+X 站立/趴下**。低命令（v13：vx=0.2 后退、vx=0.3 仅 0.125 m/6 s）尚未验收。`vy`、`rz`、
  **摔倒恢复**、随机摔倒演示、cancel/abort、`mode:=fast`、长时稳定性未测。
- `unitree_guide_controller` 能加载为 active，但未做控制/运动验收。
- `use_sim_time=false`（没有 `/clock`）；`basicTimeStep=2 ms`、`update_rate=500`；实测
  updates≈390–420 Hz、inference≈50 Hz，Webots realtime 略低于实时；wall-clock 与仿真时间不
  严格一致。
- 只导出 12 关节 + IMU + odometer；没有 `foot_force`/相机/激光。torque PD 近似电机、按
  `wb_motor_get_max_torque()` 钳位，`Go2.proto` 的 calf `maxTorque 35.55` 与训练 `torque_limits`
  45.43 不完全一致；初始保持 kp=40/kd=2 是经验值，未与 MuJoCo/真机做动力学等价校准。
- 世界是最小平地；没有调参/地形/碰撞对比；没有自动化 pytest/CI 门禁（smoke 是手工脚本），
  Webots/ROS webots 包版本未锁。
- 修复/排错：[troubleshooting.md](troubleshooting.md) 的 Webots 小节。

相关：[quickstart.md §8](quickstart.md) · [hardwares/README.md](../hardwares/README.md) ·
[controllers/README.md](../controllers/README.md) · [todo.md](../todo.md) ·
[validation/README.md](validation/README.md)
