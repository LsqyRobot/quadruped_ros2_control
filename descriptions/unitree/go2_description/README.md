# Unitree Go2 Description

This repository contains the urdf model of go2.

![go2](../../../.images/go2.png)

Tested environment:

* Ubuntu 24.04
    * ROS2 Jazzy
* Ubuntu 22.04
    * ROS2 Humble

> **Scope**: OCS2 controller entry/config are kept for optional use, but the
> current validation flow only starts the guide and RL controllers. OCS2 dependencies
> are not installed/validated in this round.

## 1. Build

```bash
cd ~/ros2_ws
colcon build --packages-up-to go2_description --symlink-install
```

## 2. Visualize the robot

To visualize and check the configuration of the robot in rviz, simply launch:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch go2_description visualize.launch.py
```

## 3. Launch ROS2 Control

### 3.1 Mujoco Simulator or Real Go2 Robot
> **About Real Go2 Robot**: To switch the Unitree Hardware Interface to the real robot, you need to change the config at `xacro/ros2_control.xacro`.
> * Config guide could be found at [UnitreeHardwareInterface](../../../hardwares/hardware_unitree_sdk2)
> * Don't forget to disable the **Official Locomotion Controller** in the robot before the test
> * To use Unitree's remote controller, see [UnitreeJoystickInput](../../../commands/unitree_joystick_input)
> * Always test on simulator first before deploying to the real robot.
* Unitree Guide Controller
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch unitree_guide_controller mujoco.launch.py
  ```
* OCS2 Quadruped Controller
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch ocs2_quadruped_controller mujoco.launch.py
  ```
* RL Quadruped Controller
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch rl_quadruped_controller mujoco.launch.py
  ```

### 3.2 Webots R2025a（v0.0.7 基础适配）

`robot.xacro` 在 `WEBOTS=true` 时使用 `xacro/webots_control.xacro`（`webots_quadruped_hardware/WebotsGo2System`
+ `webots_ros2_control::Ros2Control`）；由 [webots_quadruped_hardware](../../../hardwares/webots_quadruped_hardware/README.md)
的 launch 自动生成 URDF/PROTO/world 并启动本机 Webots。已验证 headless + RL stand-up smoke：

```bash
ros2 launch webots_quadruped_hardware webots.launch.py gui:=false
```

不启动 `unitree_mujoco`，与 MuJoCo 路径互斥（不要同时跑）。限制见
[hardwares/webots_quadruped_hardware/README.md](../../../hardwares/webots_quadruped_hardware/README.md)。
