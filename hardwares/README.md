# 硬件层（hardwares）：`ros2_control` 如何使用它，以及非 ROS 话题下如何兼容 MuJoCo 与真机

> 适用对象：想看懂 `hardware_unitree_sdk2`、准备接新仿真器/新硬件，或准备写一个新的
> `ros2_control` hardware plugin 的开发者。
> 具体包的参数、构建与限制见 [hardware_unitree_sdk2/README.md](hardware_unitree_sdk2/README.md)。

## 0. 先给结论

1. **`controller_manager` 不是通过 ROS 话题使用硬件模块的。** 它在进程内通过
   `hardware_interface::SystemInterface` 的 C++ 接口（`read` / `write` 和 state / command
   interface 句柄）使用硬件；在 URDF 里用 `<ros2_control>` 声明 **插件名 + 关节/传感器 +
   接口名**，再由 `pluginlib` 把插件名解析成 C++ 类。
2. **控制器也不从 `/joint_states`、`/imu` 这类话题读反馈。** 状态通过 controller 在
   `state_interface_configuration()` 中声明的 state interface 句柄进入 `update()`；硬件
   `read()` 填入这些内存；`joint_state_broadcaster` / `imu_sensor_broadcaster` 再把 state
   interface 广播成 ROS2 话题。**话题是输出/外部输入，不是 controller ↔ hardware 的内部通道。**
3. **MuJoCo 和真机的兼容点是“同一套 Unitree SDK2 协议 + 同一个硬件插件”，不是话题桥。**
   `hardware_unitree_sdk2/HardwareUnitree` 的 `read/write` 直接收发 unitree_sdk2 的
   `rt/lowstate`、`rt/lowcmd`、`rt/sportmodestate`（CycloneDDS）。外部
   `unitree_mujoco` 的 `Go2Bridge` 和真机上的 Unitree low-level 服务都是这些通道的 peer；
   对 `controller_manager` 来说，它们都只是 `HardwareUnitree` 背后的“机器人侧端点”。
4. **换仿真器/换硬件不必换控制器。** 只要另一个 `SystemInterface` 插件暴露同样的接口名
   （或改控制器声明的接口名）并满足同样的时序语义即可（见 §3.4）。仓库里有两个这样的插件：
   MuJoCo/真机用 `hardware_unitree_sdk2/HardwareUnitree`；Webots 用
   `webots_quadruped_hardware/WebotsGo2System`（§3.5，同一批接口名，控制器不变）。

```text
controller_manager 进程
 ├─ controller_manager / ResourceManager
 │    └─ pluginlib ──→ hardware_unitree_sdk2/HardwareUnitree : SystemInterface
 │            read():  LowState/SportModeState → state arrays
 │            write(): command arrays → LowCmd (12 motors + CRC32)
 │            ↕ unitree_sdk2 ChannelSubscriber / ChannelPublisher
 │            CycloneDDS：rt/lowstate ↑  rt/sportmodestate ↑  rt/lowcmd ↓
 ├─ controller_manager 依次调 read → 各 controller.update → write
 │    控制器只在 update 中通过 state/command interface 句柄读写
 └─ broadcasters：把 state interface 输出成 /joint_states、/imu_sensor_broadcaster/imu
                     外部输入：/control_input、StandUp Action、rqt → controller
```

## 1. 调用链：从 launch 到 read/update/write

以 `ros2 launch rl_quadruped_controller mujoco.launch.py ...` 为例（实际 launch 在
[quadruped_bringup/mujoco.launch.py](../libraries/quadruped_bringup/launch/mujoco.launch.py)）。

### 1.1 xacro → URDF：声明硬件合同

`robot.xacro` 默认 include
[ros2_control.xacro](../descriptions/unitree/go2_description/xacro/ros2_control.xacro)；
`WEBOTS=true` 时改 include
[webots_control.xacro](../descriptions/unitree/go2_description/xacro/webots_control.xacro)
（插件换成 `webots_quadruped_hardware/WebotsGo2System`，并追加 `<webots>` 插件声明，见 §3.5）。
MuJoCo/真机路径的 `ros2_control.xacro` 如下：

```xml
<ros2_control name="UnitreeSystem" type="system">
  <hardware>
    <plugin>hardware_unitree_sdk2/HardwareUnitree</plugin>
    <!-- 真实机器人 / 自定义域：<param name="domain">...</param> -->
    <!-- <param name="network_interface">...</param> -->
  </hardware>

  <joint name="FL_hip_joint">
    <command_interface name="position"/>
    <command_interface name="velocity"/>
    <command_interface name="effort"/>
    <command_interface name="kp"/>
    <command_interface name="kd"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>
  <!-- 其余 11 个关节同理；传感器：imu_sensor / foot_force / odometer -->
</ros2_control>
```

这份 XML 是整个边界的“合同”：

- `<plugin>` 指定 `resource_manager` 要加载哪个 C++ 类；
- `<param>` 是传给 `HardwareUnitree::on_init()` 的 `info.hardware_parameters`；
- 每个 `<joint>`、`<sensor>` 下的 `command_interface` / `state_interface` 名字，就是之后
  hardware 导出的句柄名，也是 controller 申请接口时的名字。

### 1.2 launch：`robot_description` → controller_manager

1. launch 先用 `xacro.process_file()` 生成 `robot_description`（URDF 字符串），交给
   `robot_state_publisher`；后者在 `/robot_description` 发布。
2. 启动 `controller_manager/ros2_control_node`（guide 用仓库内的
   `quadruped_control_node`），参数是
   [robot_control.yaml](../descriptions/unitree/go2_description/config/robot_control.yaml)：
   `update_rate: 500`，以及 `joint_state_broadcaster`、`imu_sensor_broadcaster` 和本次选中的
   controller 类型。launch 把 controller_manager 的 `~/robot_description` remap 到
   `/robot_description`，所以它拿到包含 `<ros2_control>` 的 URDF。
3. `controller_manager` 的 `hardware_interface::ResourceManager` 解析 `<ros2_control>`，通过
   `pluginlib` 找到 `hardware_unitree_sdk2/HardwareUnitree`，加载库并实例化；随后按生命
   周期调用 `on_init` / 配置 / 激活（本插件只重写了 `on_init`，其余用基类默认实现）。
4. 最后 `spawner` 依次 spawn `joint_state_broadcaster`、`imu_sensor_broadcaster`、目标
   controller；它们加载时才申请自己声明的 state / command interface。

> 因此“写到这里就可以”不是靠猜：**URDF 的 `<ros2_control>` 是入口**，`pluginlib` 的
> 导出和 `SystemInterface` 子类是指向实现的两座桥。缺任何一环都会在 controller_manager
> 启动阶段（加载 hardware 或 spawn controller）报错，而不是等到运动时才失败。

### 1.3 pluginlib 如何知道 `hardware_unitree_sdk2/HardwareUnitree` 是什么

三处必须配套（缺一不可）：

| 位置 | 作用 |
|---|---|
| [HardwareUnitree.xml](../hardwares/hardware_unitree_sdk2/HardwareUnitree.xml) | `<class name="hardware_unitree_sdk2/HardwareUnitree" type="HardwareUnitree" base_class_type="hardware_interface::SystemInterface">`；`name` 必须等于 URDF `<plugin>` 文本 |
| [CMakeLists.txt](../hardwares/hardware_unitree_sdk2/CMakeLists.txt) | `pluginlib_export_plugin_description_file(hardware_interface HardwareUnitree.xml)` 把 XML 安装并注册到 `hardware_interface` 的 plugin map；同时把包安装到 `lib/` |
| [HardwareUnitree.cpp](../hardwares/hardware_unitree_sdk2/src/HardwareUnitree.cpp) | `PLUGINLIB_EXPORT_CLASS(HardwareUnitree, hardware_interface::SystemInterface)`；类继承 `hardware_interface::SystemInterface` |

`package.xml` 的 `hardware_interface`/`pluginlib`/`rclcpp`/`rclcpp_lifecycle` 依赖，以及
`ament_export_dependencies`/`ament_export_targets` 让下游能找到库和头文件。新写一个
hardware 包时照抄这三处，再在 xacro 中把 `<plugin>` 换成新包名即可进入同一条加载链。

### 1.4 `HardwareUnitree` 在生命周期里做什么

代码：[include/hardware_unitree_sdk2/HardwareUnitree.h](../hardwares/hardware_unitree_sdk2/include/hardware_unitree_sdk2/HardwareUnitree.h)、
[src/HardwareUnitree.cpp](../hardwares/hardware_unitree_sdk2/src/HardwareUnitree.cpp)。

- **`on_init(info)`**
  - 取 `info_.joints` 里的 state interface 名字，按关节名建立 `joint_interfaces` 映射；
  - 读取 `info.hardware_parameters`：`domain`（默认 1）、`network_interface`（默认 `lo`）、
    `show_foot_force`（默认 false）；
  - `ChannelFactory::Instance()->Init(domain_, network_interface_)`，创建
    `rt/lowcmd` publisher、`rt/lowstate` + `rt/sportmodestate` subscriber；回调只把收到的
    消息拷贝进 `low_state_` / `high_state_`；
  - 初始化 `LowCmd_` head/level/motors。**注意**：`HardwareUnitree::on_init` 首尾各调用了一次
    `SystemInterface::on_init(info)`（已知小问题，见 [todo.md](../todo.md)），新写插件不要照抄。
- **`export_state_interfaces()` / `export_command_interfaces()`**
  - 返回 `StateInterface` / `CommandInterface` 列表，句柄指向插件内部的 `std::vector<double>`；
  - 每个句柄的名字就是 `<joint/sensor name>/<interface name>`，必须与 URDF 和 controller 声明
    完全一致；controller_manager 用这些名字做 claim（所有权）和借用。
- **`read(time, period)`**（每个 update cycle 调一次）
  - 从 `low_state_` 取 12 个电机的 `q/dq/tau_est`、IMU 四元数/角速度/加速度、
    `foot_force[0..3]`；从 `high_state_` 取基座 `position.xyz`/`velocity.xyz` 到 odometer
    数组；然后返回 OK。
- **`write(time, period)`**
  - 把 12 个电机的 command 数组写成 `LowCmd_` 的 `q/dq/kp/kd/tau`（`mode=0x01`），填充
    `crc32` 后 `low_cmd_publisher_->Write()` 发出；返回 OK。
- **`on_configure` / `on_activate` / `on_deactivate` / `on_cleanup` / `on_error`** 当前用
  `SystemInterface` 默认实现。没有显式线程启动/停止；DDS 接收回调与 controller_manager
  update 线程并发访问 `low_state_`，且 `read()` 返回 OK、无状态超时/连接健康检查——这些都
  是已知开放项，见 [todo.md](../todo.md)。

### 1.5 一个控制周期长什么样

`controller_manager` 在每个 `update_rate`（本仓库 **500 Hz**）周期中：

```text
hardware.read(time, period)
  → 各 active controller.update(time, period)  ← 读 state 句柄、算控制量、写 command 句柄
  → hardware.write(time, period)
  → broadcasters 更新（把 state 句柄的值发成 ROS2 话题）
```

- RL 控制器在 `command_interface_configuration()` / `state_interface_configuration()` 中列出
  自己需要的接口（例如 `FL_hip_joint/position`、`imu_sensor/orientation.w`）；
  `controller_manager` 在 spawn 时检查这些接口是否存在并被 hardware 导出，claim 成功后才
  进入 active 并周期调用 `update()`。
- 因此接口名的对应关系是：**URDF 声明 ↔ hardware 导出 ↔ controller 申请** 三处一致；
  任一处名字/数量不对，controller 就无法启动（`controller_manager` 日志会给出未声明/已被
  占用的接口）。
- 两个 broadcaster 同样只读 state interface：`joint_state_broadcaster` → `/joint_states`；
  `imu_sensor_broadcaster` → `/imu_sensor_broadcaster/imu`。**把 `/joint_states` 发回给
  hardware 或让 controller 去订阅它，都不是本仓库的路径。**

当前 RL / guide 控制器实际申请的是关节 position/velocity/effort（加命令侧的 kp/kd 等，
以各自 YAML `command_interfaces`/`state_interfaces` 为准）和 `imu_sensor`；`foot_force`、
`odometer` 两个 sensor 已被 hardware 导出并在 xacro 中声明，但当前控制器没有 claim 它们
（留给后续控制器/观测扩展）。接口表见 §2。

## 2. 接口契约（Go2 / `hardware_unitree_sdk2`）

| 类别 | 名称 | 说明 |
|---|---|---|
| joint command | `position`, `velocity`, `effort`, `kp`, `kd` | 每个关节 5 个；`write()` 填 LowCmd 的 `q/dq/tau/kp/kd`，`mode=0x01` |
| joint state | `position`, `velocity`, `effort` | 每个关节 3 个；来自 LowState `motor_state[i].q/dq/tau_est` |
| sensor `imu_sensor` | `orientation.w/x/y/z`（LowState `quaternion` 顺序 w,x,y,z）、`angular_velocity.x/y/z`、`linear_acceleration.x/y/z` | 10 维；`imu_sensor_broadcaster` 读取 |
| sensor `foot_force` | `FL`, `FR`, `RL`, `RR` | 4 个；来自 LowState `foot_force`（Go2 wire 顺序 FR, FL, RR, RL，按名字映射） |
| sensor `odometer` | `position.x/y/z`, `velocity.x/y/z` | 来自 `rt/sportmodestate`（`high_state_`）；当前未消费 |
| 硬件参数 | `domain`, `network_interface`, `show_foot_force` | 来自 xacro `<param>`；当前 xacro 里写了注释示例，默认值在代码中是 `domain=1`、`network_interface=lo`、`show_foot_force=false` |

**关节顺序是容易踩的坑**：公开接口顺序是 **FL, FR, RL, RR**；Unitree Go2 的 wire 顺序
（LowState/LowCmd `motor_state`/`motor_cmd`）是 **FR, FL, RR, RL**。`HardwareUnitree` 按关节名
（`FR_` → 0、`FL_` → 1、`RR_` → 2、`RL_` → 3；hip/thigh/calf → 0/1/2）映射，不是按列表顺序
直接用；foot force 同样按名字映射。新增/改接口顺序时不要破坏这层 name mapping。

> 其他机型：**v0.0.8 新增 G1 29-DoF 的 `HardwareUnitreeG1`**（同包的第二个 pluginlib 类，
> `unitree_hg`，仅 PASSIVE/MuJoCo，见
> [g1_description README](../descriptions/unitree/g1_description/README.md)）。Go2 的
> `HardwareUnitree`/映射仍只验证 Go2；AS2-W 需要不同 DOF（12 腿 + 4 轮）与 `unitree_hg` 硬件
> 接口，见 [todo.md](../todo.md)。Go1/A1/Aliengo 等描述包未接入当前硬件/仿真验收。

### AS2-W 轮臂实验专用接口

[`ocs2_wheel_arm_controller/MujocoSystem`](../controllers/ocs2_wheel_arm_controller/README.md) 在
`ros2_control_node` 进程里维护自己的 MuJoCo 场景，不开 Unitree DDS 通道。
`read()` 读取 22 个关节的 `position` 和 `scene/*` 仿真时间、位姿、门角、把手角与接触量。
`write()` 将四个 `*_foot/velocity` 和六个臂关节 `position` 交给限力矩伺服，推进 2 ms。
腿部由场景内部保持支撑姿态。门与把手没有电机。Webots 复核直接调用同一任务代码和 Webots C API。

## 3. 非 ROS 话题的通信：MuJoCo 与真机怎么共用一个硬件插件

### 3.1 实际传输是 Unitree SDK2 的 DDS 通道，不是 ROS 2 topic

`HardwareUnitree` 用 `unitree_sdk2` 的 `ChannelPublisher` / `ChannelSubscriber`，通道名：

| 方向 | DDS 通道 | 内容 |
|---|---|---|
| robot → hardware | `rt/lowstate` | 12 电机 q/dq/tau_est、IMU、foot_force 等 |
| hardware → robot | `rt/lowcmd` | 12 电机 q/dq/kp/kd/tau + CRC |
| robot → hardware | `rt/sportmodestate` | 基座位置/速度（odometer）等高层状态 |

这些是 **CycloneDDS** 的 DDS channel（不是 ROS2 topic）；`unitree_sdk2` 自带 CycloneDDS，
`ChannelFactory::Init(domain, interface)` 用 `domain_` 与 `network_interface_` 初始化。
ROS2 侧同时存在 FastDDS；两套 DDS 用不同的 domain（Unitree domain 1 vs ROS domain 0/43/…），
互不混淆。`scripts/env.sh` 固定 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，不要改成 cyclonedds
（会与 bundled CycloneDDS 冲突）。

### 3.2 仿真端：`unitree_mujoco` 的 Go2Bridge 就是“机器人侧”

外部 `~/quadruped_deps/unitree_mujoco` 的 `simulate/src/unitree_sdk2_bridge.h` 中
`Go2Bridge` 订阅 `rt/lowcmd`、发布 `rt/lowstate` / `rt/sportmodestate`：

- 收到 `rt/lowcmd` 后按 `tau + kp*(q_cmd - q) + kd*(dq_cmd - dq)` 计算并写入 MuJoCo 的
  `mj_data->ctrl`（所以控制律是硬件侧给的 q/dq/kp/kd/tau，仿真只执行关节力矩）；
- 以 `bridge_rate_hz`（默认 500，与 `controller_manager.update_rate` 对齐）把 MuJoCo 的
  `sensordata` 组装成 `LowState`（电机 q/dq/tau_est、IMU、foot_force）和 `SportModeState`
  （基座 position/velocity）发回；不经过 ROS2 话题，也不经过 controller_manager。

因此数据流是：

```text
HardwareUnitree.write() → LowCmd → rt/lowcmd   → Go2Bridge（MuJoCo）→ 关节力矩 → 物理
HardwareUnitree.read()  ← LowState ← rt/lowstate ← Go2Bridge（MuJoCo）← 仿真传感器
```

### 3.3 真机：同一个硬件插件，换掉“机器人侧端点”

真机上的 Unitree Go2 low-level 服务就是 `rt/lowcmd` / `rt/lowstate` /
`rt/sportmodestate` 的对端（通过 unitree_sdk2 + CycloneDDS）。所以：

- **控制器看到的接口完全相同**：同样的 URDF、同样的 `HardwareUnitree`、同样的
  command/state handle names、同样的 500 Hz `read/update/write`；`rl_quadruped_controller`、
  `unitree_guide_controller`、rqt、Action 都不用改。
- **要换的只是硬件参数与启动方式**：把 xacro 中注释掉的
  `<param name="domain">` / `<param name="network_interface">` 改成真机所在的 DDS domain
  和网卡（例如机器人网口/网段），不再启动 `unitree_mujoco`（用 `start_sim:=false` 或只用
  不启动仿真器的 launch/硬件节点）。`domain` 与 `network_interface` 必须和真机的
  unitree_sdk2 配置一致，否则 DDS 互相发现不到（表现为没有 LowState / 不发命令）。
- **真机当前未验收**：本仓库的验证都在 MuJoCo（WSLg/loopback）完成；没有验证真实 Go2 的
  low-level 模式切换、DDS 网卡/domain、固件/协议差异、急停/扭矩关断、通信超时和安全性。
  在真机上运行前必须有独立的硬件急停/吊装等安全措施，不能把仿真跑通当作硬件验收。

| 项 | MuJoCo 仿真（当前已验证） | 真实 Go2（未验证） |
|---|---|---|
| “机器人侧” peer | `unitree_mujoco` Go2Bridge | Go2 的 Unitree low-level 服务 |
| 传输 | CycloneDDS，`rt/lowcmd` / `rt/lowstate` / `rt/sportmodestate` | 同一协议与通道名 |
| domain / 网卡 | 默认 `domain=1`、`interface=lo`（launch 默认 `sim_domain_id=1`/`sim_interface=lo`） | 真机的 domain / 网卡，需写进 xacro `<param>`（当前 xacro 为注释示例） |
| 硬件插件/URDF | `hardware_unitree_sdk2/HardwareUnitree` + `ros2_control.xacro` | **相同** |
| 控制器 / rqt / Action | `rl_quadruped_controller` 等 | **相同** |
| 启动 | `mujoco.launch.py` 默认启动仿真器 | 不启动仿真器；用硬件 launch 或 `start_sim:=false` |
| 状态 | 已验证（WSLg，单机） | 未验证：低层模式、DDS、固件、急停/安全 |

### 3.4 如果对方不是 Unitree SDK2 协议（其他仿真器 / 只给 ROS 话题）

`ros2_control` 只要求 **hardware interface 合同**；通信协议由 hardware plugin 决定，没有
“必须走 ROS 话题”的约束。具体有两条路：

1. **给新仿真器/新硬件写一个 `hardware_interface::SystemInterface` 插件**：在 `read/write`
   里用你的传输（厂商 SDK、共享内存、仿真器 API、甚至 ROS topic）收发数据，按 §2 暴露同样
   的 interface 名；xacro 的 `<plugin>` 指向它。控制器的 `command/state_interface_configuration`
   不用改（或只改接口名/参数）。**兼容标准是“导出的接口名与语义”以及“机器人侧协议满足
   你的传输”，而不是是否使用 ROS 话题。**
2. **如果只想用 ROS 话题对接一个现有节点**：也可以写一个“topic-backed”的
   `SystemInterface` 插件：在 `write()` 里把 command 句柄发布成话题，在 `read()` 里把订阅
   到的最新状态填回 state 数组——但控制器的 state 仍来自 `read()`，它不会直接订阅
   `/joint_states`。这种桥接会引入话题延迟/丢帧，需自行处理时序、超时、锁和安全；本仓库
   当前没有这条路径。

**不要做的两件事**：把 `/joint_states` 或 `/imu` 当作 controller 的反馈输入（它们只是
broadcaster 的输出）；或者让 controller 直接调用 unitree_sdk2（会绕过 hardware interface、
让 MuJoCo/真机无法替换，也破坏 controller_manager 的接口所有权）。

### 3.5 Webots：另一个 SystemInterface 插件（不经过话题，也不复用 Unitree DDS）

Webots 路径的适配代码与说明：[webots_quadruped_hardware/README.md](webots_quadruped_hardware/README.md)。
它不是“把 MuJoCo 的 DDS 桥接到 Webots”，而是**实现同一个接口合同的另一份硬件插件**：

```text
Webots R2025a ── Robot go2（Go2.proto，controller="<extern>"；Robot 自身带 Physics/boundingObject）
   └─ webots_ros2_driver / WebotsNode（webots_ros2_control::Ros2Control 驱动插件）
        └─ WebotsGo2System（webots_ros2_control::Ros2ControlSystemInterface 子类）
             ├─ read():  PositionSensor → q；q 差分 → dq；torque feedback → effort；
             │           InertialUnit + Gyro + Accelerometer → imu_sensor；GPS → odometer
             └─ write(): tau = effort + kp*(q_des−q) + kd*(dq_des−dq) → wb_motor_set_torque()
        └─ controller_manager（内嵌在 Webots driver 进程内，update_rate=500）
             └─ rl_quadruped_controller / guide / broadcasters（与 MuJoCo 完全相同）
```

和 §3.2 的 MuJoCo 路径相比：

| 项 | MuJoCo（主要验证路径） | Webots（v0.0.9 真接入） |
|---|---|---|
| 控制器看到的东西 | joint command/state + IMU 接口名 | **相同**（同一份控制器/rqt/FSM 代码） |
| controller_manager 在哪 | 独立 `ros2_control_node` 进程 | 由 `webots_ros2_control::Ros2Control` 内嵌在 Webots external controller 进程 |
| 传输 | Unitree SDK2 / CycloneDDS（`rt/lowcmd` 等） | Webots C API（进程内直接调用） |
| 硬件插件 | `hardware_unitree_sdk2/HardwareUnitree` | `webots_quadruped_hardware/WebotsGo2System`，base 为 `webots_ros2_control::Ros2ControlSystemInterface` |
| 启动 | `mujoco.launch.py` + 外部 `unitree_mujoco` | `ros2 launch webots_quadruped_hardware webots.launch.py`（本机 Webots，`--protocol=ipc`） |
| 状态 | MuJoCo 全量验证（v0.0.6）；**walk_natural v13**：MuJoCo 6 s body_x 2.018 m、无跌倒；Webots 8 s smoke `body_x=1.523 m`（默认 sim time；wall 回退 1.598 m）通过 | v0.0.9：base 物理修复（Robot 自身 Physics，旧版被钉住）、GPS odometer；**旧权重** headless `vx=0.5` 3 s 0.546 m→停、PS5 L2+X 通过；**当前 v13** 8 s smoke PASS、PS5 控制视频见 docs/validation/v0.0.10；v0.0.10 默认 `/clock` 仿真时间（PS5 全流程 sim PASS）；GUI 启动/Go2 可见/guide 加载通过；`vy`/`rz`/低命令/摔倒恢复未验收 |

关键差异与限制（详见包 README §7）：`webots_ros2_control` 的 `Ros2Control` 用自带的
`webots_ros2_control::Ros2ControlSystemInterface` 加载 hardware（我们的类继承它，而不是直接继承
`SystemInterface`）；`Ros2Control` 在 Webots driver 的回调里直接调 `controller_manager`，
不经过 ROS topic，也没有单独的 `ros2_control_node`。Webots 侧导出 12 关节 + IMU + GPS
`odometer`（无 foot_force/相机）；用 torque PD 近似控制器输出；固定 2 ms 步长；v0.0.10 起
Webots 默认 `use_sim_time:=true`（`Ros2Supervisor` `/clock`），MuJoCo 默认墙钟、`use_sim_time:=false`
回退。**base 物理结构很关键**：顶层 Robot 必须有 Physics 且设备/关节直接挂在其下；旧版把 Physics
放在 `trunk` 子 Solid 会让 base 被固定在静态环境（只动腿、不移动）。已验证 RL StandUp、`vx`
前进/停止、PS5 L2+X、GUI 启动；`vy`/`rz`、摔倒恢复、随机摔倒演示、`mode:=fast`、长时稳定性、
guide 运动未验收。**Webots smoke 通过不代表 MuJoCo 等价性、真实倒地/真机验收。**

## 4. 新增/修改硬件模块的验收清单（“怎么知道写到这里就可以”）

1. **接口合同**：在 URDF `<ros2_control>` 中声明 hardware plugin、每个 joint 的
   command/state interfaces，以及 sensors；确认接口名和数量与目标 controller 的
   `command_interface_configuration()` / `state_interface_configuration()`、YAML 参数一致。
2. **插件导出**：类继承 `hardware_interface::SystemInterface`；实现 `on_init`、
   `export_state_interfaces`、`export_command_interfaces`、`read`、`write`；有
   `PLUGINLIB_EXPORT_CLASS`；XML 的 `name` 与 `<plugin>` 一致；CMake 有
   `pluginlib_export_plugin_description_file` 并安装 XML。
3. **生命周期/线程**：在 `on_init` 读取 `hardware_parameters`；若创建线程/订阅在
   `on_activate`/`on_deactivate` 正确启停；`read()`/`write()` 不阻塞；与回调共享的状态有锁
   或原子快照；有超时/断连健康判定（当前 Go2 插件还没有，属显式 TODO）。
4. **时序**：`read/update/write` 在同一 update rate（500 Hz）下稳定；`write` 发出的命令与
   `read` 的传感器时间/计数对齐；`bridge_rate_hz == controller_manager.update_rate`；
   domain / interface 在两端一致。
5. **启动验证**（launch 后另开终端）：

   ```bash
   ros2 control list_hardware_components      # UnitreeSystem 或 WebotsGo2System：active? plugin 名称?
   ros2 control list_hardware_interfaces      # 12 关节的 command/state + 对应 sensor 是否存在
   ros2 control list_controllers              # joint_state_broadcaster / imu_sensor_broadcaster / 目标 controller 均 active
   ```

   Webots 用 `ros2 launch webots_quadruped_hardware webots.launch.py gui:=false` 启动（controller_manager
   在 driver 进程内）；MuJoCo 用 `mujoco.launch.py`。两种路径的 `list_*` / Action / rqt 命令相同。

   能列出并 active 说明 plugin 加载、接口 claim 和 controller 启动成功；再发 `/control_input`
   或 Action，配合 `ros2 topic echo /joint_states`、日志里的 Switched/FSM 确认 `read/write`
   真的在跑。
6. **回归**：运行 `bash scripts/run_tests.sh -m "not integration"`；
   `tests/test_static_config.py` 已检查 `HardwareUnitree.xml`、xacro plugin/接口/sensor 名、
   关节顺序、`HardwareUnitree` 类导出等契约；涉及实际控制时再跑 RL probe / rqt / 随机摔倒
   演示或 MuJoCo 集成测试。

更完整的新硬件/新机器人检查项见 [todo.md](../todo.md)；状态机见
[../docs/state_machine/README.md](../docs/state_machine/README.md)。

## 5. 包与相关文件

| 文件/目录 | 内容 |
|---|---|
| [hardware_unitree_sdk2/README.md](hardware_unitree_sdk2/README.md) | 当前 Go2 硬件插件：参数、接口、构建、仿真/真机配置、限制 |
| [hardware_unitree_sdk2/src/HardwareUnitree.cpp](hardware_unitree_sdk2/src/HardwareUnitree.cpp) | `on_init`、DDS 通道、`read`/`write`、CRC |
| [hardware_unitree_sdk2/HardwareUnitree.xml](hardware_unitree_sdk2/HardwareUnitree.xml) | pluginlib 插件声明 |
| [webots_quadruped_hardware/README.md](webots_quadruped_hardware/README.md) | Webots Go2 硬件插件：机制、启动、已验证 smoke、限制 |
| [../descriptions/unitree/go2_description/xacro/webots_control.xacro](../descriptions/unitree/go2_description/xacro/webots_control.xacro) | `WEBOTS=true` 的 `<ros2_control>` + `<webots>` 声明 |
| [../descriptions/unitree/go2_description/xacro/ros2_control.xacro](../descriptions/unitree/go2_description/xacro/ros2_control.xacro) | Go2 `<ros2_control>` 声明（默认） |
| [../libraries/quadruped_bringup/launch/mujoco.launch.py](../libraries/quadruped_bringup/launch/mujoco.launch.py) | robot_description/controller_manager/spawner 与仿真器启动 |
| [../tests/test_static_config.py](../tests/test_static_config.py) | 硬件/URDF/plugin 静态契约断言 |
| [../todo.md](../todo.md) | 未验收项：真实硬件、通信超时/线程安全、AS2-W 等 |

> 本文档约定：README 只做导航和最短路径；硬件的 controller_manager 机制、接口合同、
> 非话题通信兼容写在这里。修改 `HardwareUnitree` 的接口/参数、xacro `<ros2_control>` 或
> 新增 hardware 插件时，同步更新本文与包 README、[tests/README.md](../tests/README.md) 和
> [docs/state_machine/README.md](../docs/state_machine/README.md)（若涉及 controller 行为）。
> Webots 适配的变更还要同步 [webots_quadruped_hardware/README.md](webots_quadruped_hardware/README.md)、
> [docs/webots.md](../docs/webots.md) 与 [docs/quickstart.md](../docs/quickstart.md) 的 Webots 小节。
