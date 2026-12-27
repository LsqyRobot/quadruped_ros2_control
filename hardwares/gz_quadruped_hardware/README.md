# gz_quadruped_hardware — Gazebo 可选硬件插件（未验收）

本包是 [gz_ros2_control](https://github.com/ros-controls/gz_ros2_control) 的修改版，提供
Gazebo 侧的 `hardware_interface` 插件：

```xml
<plugin>gz_quadruped_hardware/GazeboSimSystem</plugin>
```

- 插件类：`gz_quadruped_hardware::GazeboSimSystem`，基类
  `gz_quadruped_hardware::GazeboSimSystemInterface`（实现 `ros2_control`
  `hardware_interface::SystemInterface`）；XML 为
  [gz_quadruped_hardware.xml](gz_quadruped_hardware.xml)，构建目标名为
  `gz_quadruped_plugins`。
- 选中方式：`robot.xacro` 在 `GAZEBO=true` 时 include
  [gazebo.xacro](../../descriptions/unitree/go2_description/xacro/gazebo.xacro)，其
  `<ros2_control>` 用本插件；默认 `GAZEBO=false` 时使用 `ros2_control.xacro` 的
  `hardware_unitree_sdk2/HardwareUnitree`（当前 MuJoCo 验证路径）。
- 通信：走 Gazebo transport / 传感器接口，不是 ROS2 话题；对外暴露的 joint state/command
  接口名与 `hardware_unitree_sdk2` 对齐，因此控制器不需要改（接口合同见
  [../README.md](../README.md) §2）。
- **状态：可选、未在当前环境构建/验收**：当前验证只在 MuJoCo + `hardware_unitree_sdk2`
  完成；本插件保留用于以后的 Gazebo 对照/迁移。使用前需补齐 Gazebo/ros_gz 依赖并单独验证，
  不要把它当作当前已验证路径。

相关：[hardwares/README.md](../README.md)（硬件层机制、非话题通信与 MuJoCo ↔ 真机兼容，见其 §3）、
[go2_description/gazebo.xacro](../../descriptions/unitree/go2_description/xacro/gazebo.xacro)、
[../../todo.md](../../todo.md)。
