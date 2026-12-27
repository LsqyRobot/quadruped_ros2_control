# Webots 仿真适配（R2025a，v0.0.7 基础适配）

> 入口指南。机制细节、实现、参数、验证结果与完整限制在
> [../hardwares/webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md)；
> 硬件层与 MuJoCo/真机路径的关系见 [../hardwares/README.md](../hardwares/README.md) §3.5。

## 1. 当前状态

- **已做**：Webots R2025a（Linux 本机，WSL2）的 Go2 硬件插件 `webots_quadruped_hardware/WebotsGo2System`、
  `webots_ros2_control` 启动集成、URDF/PROTO/world 生成、broadcasters + RL controller spawn；headless
  smoke：从 PASSIVE 调 StandUp Action **成功进入 RL locomotion**（`gz=-1.0`、`joint_error≈0.174 rad`；
  `stand_up` updates≈422 Hz、inference 50 Hz；0 warnings）。
- **自动 smoke**：`bash scripts/run_webots_smoke.sh`（启动 Webots + 三个控制器 + Action，检查
  `SUCCEEDED`，日志 `build/webots_smoke/`），已在本机通过。
- **未做/未验收**：guide controller、速度指令（`/control_input`）、摔倒恢复、随机摔倒演示、StandUp
  cancel、`gui:=true`、`mode:=fast`、不同地面/接触参数、长时稳定性；Windows 侧 Webots/TCP；任何
  与 MuJoCo 的数值等价/真机验收。**Webots smoke ≠ MuJoCo/真机验收**。
- **Gazebo 已移除**（`gz_quadruped_hardware`、`gz_quadruped_playground`、`gazebo*.xacro`/`gazebo.yaml`/
  `gazebo.launch.py` 及描述包中的 Gazebo 标签全部删除）；当前仿真路径 = MuJoCo（主要验证）+
  Webots（基础适配）。
- **依赖**：Webots R2025a 需单独安装（本机 `/usr/local/webots/webots`）；`webots_ros2_control` /
  `webots_ros2_driver` 2025.0.0 由 `scripts/setup_env.sh` 安装。`scripts/build.sh` 现在构建 **11** 包
  （含 `webots_quadruped_hardware`）。

## 2. 快速启动

```bash
source scripts/env.sh
bash scripts/run_webots_smoke.sh       # 自动 headless smoke：启动→StandUp→SUCCEEDED→清理（已通过）

# 手动启动（headless 已实测；GUI 加 gui:=true，但未完整验证）
ros2 launch webots_quadruped_hardware webots.launch.py gui:=false
# 另开终端（同 ROS_DOMAIN_ID，默认 0）
bash scripts/run_rqt_control.sh
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

launch 会生成 `robot_description`（`WEBOTS=true`）、`Go2.proto`（替换 mesh 路径）和 world 到
`/tmp/quadruped_webots_go2`，启动 Webots + `webots-controller --protocol=ipc`，3 s 后自动 spawn
`joint_state_broadcaster`、`imu_sensor_broadcaster`、`rl_quadruped_controller`。**不要与 MuJoCo 栈同时运行**
（默认 `ROS_DOMAIN_ID=0`；Webots 单实例端口 1234）。完整参数/清理见
[包 README §4](../hardwares/webots_quadruped_hardware/README.md#4-启动)。

## 3. 为什么不用改控制器/话题

- `webots_ros2_control::Ros2Control` 插件在 Webots external controller 进程内运行，从
  `robot_description` 的 `<ros2_control>` 加载硬件，并内嵌 `controller_manager`。
- `WebotsGo2System` 继承 `webots_ros2_control::Ros2ControlSystemInterface`，暴露与
  `hardware_unitree_sdk2/HardwareUnitree` **同名**的 12 关节 command/state + `imu_sensor`；
  `read/write` 直接调用 Webots C API（PositionSensor、Motor torque、InertialUnit/Gyro/Accelerometer），
  **不经过 ROS 话题或 Unitree DDS**。
- 因此 `rl_quadruped_controller`、rqt、StandUp Action、状态机都不变；`xacro/webots_control.xacro`
  只在 `WEBOTS=true` 时替换 hardware 声明和 `<webots>` 插件。

## 4. 已知边界（详见包 README §7 与 todo.md §8）

- 只验证了 RL stand-up smoke；`unitree_guide_controller` 等其他控制器/行为未测。
- `use_sim_time=false`（没有 `/clock`）；`basicTimeStep=2 ms`、`update_rate=500`；本机实测
  updates≈400–422 Hz，webots 实时因子略低于 1；wall-clock 与仿真时间不是严格一致。
- Webots 侧只导出 12 关节 + IMU，没有 `foot_force`/`odometer`/相机/激光；torque PD 近似电机，
  按 `wb_motor_get_max_torque()` 钳位；初始保持 kp=40/kd=2 是经验值。
- 世界是最小平地；没有调参/地形/碰撞对比；没有自动化 pytest/CI；Webots/ROS webots 包版本未锁。
- 修复/排错：[troubleshooting.md](troubleshooting.md) 的 Webots 小节。

相关：[quickstart.md §8](quickstart.md) · [hardwares/README.md](../hardwares/README.md) ·
[controllers/README.md](../controllers/README.md) · [todo.md](../todo.md) ·
[validation/README.md](validation/README.md)
