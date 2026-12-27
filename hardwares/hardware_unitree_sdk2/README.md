# hardware_unitree_sdk2 — Unitree 的 `ros2_control` 硬件插件

把 Unitree Go2（MuJoCo 里的 `unitree_mujoco` 或真机）接到 `ros2_control` 的
`hardware_interface::SystemInterface`。控制器、rqt、Action、状态机不直接接触 unitree_sdk2，
只通过 state / command interface 读写本插件暴露的数组。

> **v0.0.8 新增 `HardwareUnitreeG1`**（同包第二个 pluginlib 类）：Unitree G1 29-DoF 人形，
> `unitree_hg` 的 LowCmd/LowState、29 关节 + IMU，当前仅 **PASSIVE-only** MuJoCo 接入。
> 配置/限制/WSL eth4 说明见
> [../../descriptions/unitree/g1_description/README.md](../../descriptions/unitree/g1_description/README.md)。

> **先读 [../README.md](../README.md)**：那里解释 `controller_manager` 如何通过 URDF +
> pluginlib 找到并调用本模块、接口合同、以及“不用 ROS 话题”时 MuJoCo 与真机如何兼容。

## 1. 文件与注册关系

| 文件 | 作用 |
|---|---|
| `include/hardware_unitree_sdk2/HardwareUnitree.h` / `src/HardwareUnitree.cpp` | Go2 `HardwareUnitree final : hardware_interface::SystemInterface`；DDS 通道、`on_init`、接口导出、`read`/`write` |
| `include/hardware_unitree_sdk2/HardwareUnitreeG1.h` / `src/HardwareUnitreeG1.cpp` | G1 29-DoF `HardwareUnitreeG1`：`unitree_hg` LowCmd/LowState、按关节名映射、IMU、PASSIVE 默认 kd=1、CRC |
| `HardwareUnitree.xml` | pluginlib 声明：`name="hardware_unitree_sdk2/HardwareUnitree"`，`base_class_type="hardware_interface::SystemInterface"` |
| `CMakeLists.txt` | 构建共享库；`pluginlib_export_plugin_description_file(hardware_interface HardwareUnitree.xml)`；安装 XML/头文件/launch |
| `src/crc32.h` | `LowCmd_` 的 CRC32 |
| `launch/visualize.launch.py` | 不启动仿真器；起 `robot_state_publisher` + `controller_manager` + joint/imu broadcaster + RViz，用于看硬件/仿真器状态（不 spawn 目标 controller） |

接入点（URDF，见
[../../descriptions/unitree/go2_description/xacro/ros2_control.xacro](../../descriptions/unitree/go2_description/xacro/ros2_control.xacro)）：

```xml
<ros2_control name="UnitreeSystem" type="system">
  <hardware>
    <plugin>hardware_unitree_sdk2/HardwareUnitree</plugin>
    <!-- 真机/自定义 DDS 时取消注释并填写： -->
    <!-- <param name="domain">1</param> -->
    <!-- <param name="network_interface">enp46s0</param> -->
    <!-- <param name="show_foot_force">true</param> -->
  </hardware>
  <!-- 12 个关节 × (position, velocity, effort, kp, kd) command + 3 个 state；
       sensors: imu_sensor / foot_force / odometer -->
</ros2_control>
```

`robot.xacro` 默认 include `ros2_control.xacro`（本插件的 URDF 声明）；`WEBOTS=true` 时使用
`webots_control.xacro` 与 [webots_quadruped_hardware](../webots_quadruped_hardware/README.md) 的
`WebotsGo2System`（另一条 Webots C API 路径，接口名相同）。

## 2. 接口与映射

- **joint command**：`position`, `velocity`, `effort`, `kp`, `kd` → `LowCmd_` 每个电机的
  `q/dq/tau/kp/kd`，`mode=0x01`，写前填 `crc32`。
- **joint state**：`position`, `velocity`, `effort` ← `LowState_` 的 `q/dq/tau_est`。
- **IMU**（sensor `imu_sensor`）：`orientation.w/x/y/z`（LowState quaternion 顺序 w,x,y,z）、
  `angular_velocity.x/y/z`、`linear_acceleration.x/y/z`。
- **foot_force**（sensor `foot_force`）：`FL`, `FR`, `RL`, `RR`（Go2 wire 顺序为
  FR, FL, RR, RL，按名字映射；来自 patched `unitree_mujoco` 的 touch 传感器）。
- **odometer**（sensor `odometer`）：`position.x/y/z`, `velocity.x/y/z` ←
  `rt/sportmodestate`。当前控制器没有 claim foot_force / odometer。
- 公开关节顺序 **FL, FR, RL, RR**；wire 顺序 **FR, FL, RR, RL**。`HardwareUnitree` 用名字到
  wire index 的映射，不依赖列表顺序（`unitreeMotorIndex` / `unitreeFootForceIndex`）。

## 3. 硬件参数（xacro `<param>`）

| 参数 | 代码默认 | 说明 |
|---|---|---|
| `domain` | `1` | Unitree CycloneDDS domain，需与 Go2/`unitree_mujoco` 的 `domain_id` 相同 |
| `network_interface` | `lo` | Unitree DDS 网卡；仿真用 loopback `lo`，真机填机器人所在网卡 |
| `show_foot_force` | `false` | `true` 时 `read()` 每周期打印四足力（调试用） |

注意：默认 `xacro` 里三行 `<param>` 都是**注释状态**，插件使用上表代码默认值（1 / lo）。
`unitree_mujoco` 的 launch 默认也是 `sim_domain_id:=1`、`sim_interface:=lo`。如果改了其中
一端，另一端必须同步；真机则要在 xacro 里显式写对 domain/网卡。

## 4. 构建与运行

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
bash scripts/build.sh        # 12 包；包含本包、webots_quadruped_hardware、g1_description 与 unitree_sdk2（Conan）
```

单独验证本包的静态契约：

```bash
bash scripts/run_tests.sh -m "not integration"
```

启动完整 RL 控制栈及外部 MuJoCo 见根 [README.md](../../README.md) 和
[docs/quickstart.md](../../docs/quickstart.md)。只看状态（不 spawn 控制器）：

```bash
ros2 launch hardware_unitree_sdk2 visualize.launch.py pkg_description:=go2_description
```

`visualize.launch.py` **不启动** `unitree_mujoco`：需先单独起仿真器（或真机），且硬件参数
（domain/网卡）已与对端一致。

## 5. 仿真与真机

| 项 | MuJoCo（已验证） | 真机（未验收） |
|---|---|---|
| 对端 | `~/quadruped_deps/unitree_mujoco` 的 `Go2Bridge` | Go2 的 Unitree low-level 服务 |
| 传输 | CycloneDDS `rt/lowcmd` / `rt/lowstate` / `rt/sportmodestate`（domain 1, lo） | 同协议/通道；domain 与网卡按真机 |
| 启动 | `mujoco.launch.py` 默认 `start_sim:=true` | 不启动仿真器；用 `start_sim:=false` 或硬件 launch |
| 当前状态 | WSLg 仿真 + Action/probe/rqt 已验证 | 低层模式、DDS、固件、急停/安全均未验证 |

仿真侧 `unitree_mujoco` 的 `Go2Bridge` 订阅 `rt/lowcmd` 后，用 `tau + kp*(q_cmd−q) +
kd*(dq_cmd−dq)` 计算 `ctrl` 写进 MuJoCo；再以 `bridge_rate_hz` 发布 `LowState` /
`SportModeState`。`bridge_rate_hz` 必须和 `controller_manager.update_rate` 一致（当前均为
**500 Hz**）；launch 在不一致时会 warning。完整机制与不用 ROS 话题的原因见
[../README.md](../README.md) §3。

## 6. 当前实现限制（详见 [../../todo.md](../../todo.md)）

- **真机未验证**；当前只有 MuJoCo/WSLg 证据。真实 Go2 的 low-level 模式切换、DDS 网卡 /
  domain、协议/固件差异、急停与扭矩关断均未覆盖；不要把仿真通过等同硬件验收。
- **无通信超时 / 连接健康判定**：`read()` 始终返回 OK，使用最近一次 `low_state_`；仿真器
  或真机失联时可能继续用旧状态/零值并发送命令。没有自动安全停机。
- **回调与更新线程无锁**：LowState/SportModeState 回调写 `low_state_`/`high_state_`，
  `read()` 从 controller_manager 线程读；`low_cmd_` 只在 `write()` 中使用。需后续加锁 /
  原子快照 / 双缓冲（见 todo）。
- **没有 on_activate / on_deactivate 事件处理**；DDS 通道在 `on_init` 建立；退出/重配时
  没有显式停线程或销毁通道的代码。
- `HardwareUnitree::on_init()` 首尾各调用一次 `SystemInterface::on_init(info)`（已知
  小问题）；新插件不要照抄。
- 仅支持 Go2 12 关节及当前消息类型（`unitree_go`）；AS2-W 需要 16-DOF、轮速与
  `unitree_hg` 接口，见 [todo.md](../../todo.md) §5。
- foot_force 依赖 patched `unitree_mujoco`（原版不改时通常为 0）；`odometer` 和
  `foot_force` 已导出但当前控制器未消费。

## 7. 相关文档

- [../README.md](../README.md) — hardware 层总览、controller_manager 加载机制、“非话题”
  兼容原理与新增插件验收清单
- [../../docs/state_machine/README.md](../../docs/state_machine/README.md) — RL 状态机与
  command/接口使用
- [../../docs/validation/v0.0.6/README.md](../../docs/validation/v0.0.6/README.md) — 当前
  仿真验证记录
- [../../tests/README.md](../../tests/README.md) — 接口/插件静态契约测试
- [../webots_quadruped_hardware/README.md](../webots_quadruped_hardware/README.md) — Webots R2025a
  的 Go2 硬件插件（`WebotsGo2System`；同一批接口名，Webots C API）
- [../../todo.md](../../todo.md) — 硬件/通信/真机未验收项
