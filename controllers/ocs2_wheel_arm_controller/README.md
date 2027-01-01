# AS2-W 轮臂开门

在平地上用四个轮子驶近一扇平开门，六轴臂压下回弹把手，跟着门扇的圆弧向前推，再抬臂停车。可以手动操作，也可以把整个过程交给一个 ROS 2 Action。

## 先试一次

在已配置 ROS 2 Humble 和本仓库 Conan 依赖的工作区根目录运行。先关闭同机的其他机器人仿真和 rqt 控制栈。

```bash
bash scripts/run_wheel_arm.sh --gui
```

首次运行单独构建 OCS2 和本包。看到“就绪”后点 **自动开门**。用 **轮臂全景** 看车轮和门扇的相对位置，切到 [**机械臂特写**](../../docs/rsi/wheel_arm/arm.png) 观察肩、肘和腕关节，再用 **把手特写** 查看压头与把手的接触。标称场景从接受动作到停稳约 17.6 仿真秒。可以按 **Esc** 取消，用 **重新加载初始场景** 从头再来。

![轮臂面板，左侧为实时场景和反馈，右侧为动作、底盘和六轴点动](../../docs/rsi/wheel_arm/panel.png)

- **手动联动**　按住 W / S 前后行驶，A / D 左右转向，可同时用鼠标按住一个臂关节的 ＋ / −。也可用界面上的四个方向键。松开停止对应运动，窗口失焦清零手动输入。动作执行期间禁用点动。
- **自动接近范围**　初始门距 1.60 m。车体相对铰链的前向距离须在 1.25–1.85 m，横向偏差不超过 0.12 m，偏航不超过 0.12 rad。门须关闭、把手回位、工具无接触。按钮等待底盘连续静止 0.20 仿真秒再启用。开门前不需要手动开到把手旁。偏离起点太远时可重载。
- **取消和恢复**　停止按钮也可取消本仿真内从其他终端发起的开门动作。取消或中止会清零轮速目标，机械臂按实测关节角保持。接触阶段可能仍在压把手，车辆也有短时惯性。此时可重载场景。手动转向有轮胎滑移，注意观察实际车体位置。
- **动作回执超时**　若 5 秒未确认目标，面板会按本次目标的编号请求取消，保留重载按钮，暂停手动和自动输入。超时提示只说明已发出取消请求。请查看实时反馈，或重新加载初始场景。面板不会重发开门指令。
- **无窗口**　`bash scripts/run_wheel_arm.sh --demo` 自动跑一次并打印结果。

## 生成录像

每次运行会打印新的输出目录。先执行物理仿真并核对轨迹，再独立渲染。控制器不读取录像或回放数据。

| 在仓库根目录运行 | 输出 |
|---|---|
| `bash scripts/run_wheel_arm.sh --video` | 同一趟开门的两种视角。`open_door.mp4` 显示全景、局部特写和测量曲线，`arm_closeup.mp4` 全程跟踪机械臂 |
| `bash scripts/run_wheel_arm.sh --compare-video` | `latch_comparison.mp4` 对照直接前推和先下压再推。两侧显示各自的仿真时间和门闩挡块受力，较早结束的一侧标出末帧 |

两种模式都保存 `scene.xml`、`run.json`、`trace.csv` 和 `metrics.json`。对照模式把两次记录分在 `push_only/` 和 `open/`。两次的场景、控制程序、动力学库或时钟设置不匹配时停止生成对照录像。

## 在两个终端中操作

第一个终端开仿真。已有 GUI 时可以直接在第二个终端发指令，同一域只开一套。

```bash
bash scripts/run_wheel_arm.sh --ros
```

第二个终端在仓库根目录加载轮臂环境并发空目标。

```bash
source scripts/wheel_arm_env.sh
ros2 action send_goal /wheel_arm/open_door ocs2_wheel_arm_controller/action/OpenDoor '{}' --feedback
```

若想先试手动，以下两条各运行一次。车和臂使用独立的输入通道。关节名按字符串匹配，可同时给多个关节速度。

```bash
ros2 topic pub -r 20 --times 8 /wheel_arm/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.10}}'
ros2 topic pub -r 20 --times 8 /wheel_arm/arm_jog control_msgs/msg/JointJog \
  '{joint_names: [wrist_roll], velocities: [0.20]}'
ros2 topic echo --once /wheel_arm/state
```

| 接口 | 行为 |
|---|---|
| `/wheel_arm/cmd_vel` | 车体坐标系 `linear.x` 前进，限 ±0.25 m/s，`angular.z` 左转，限 ±0.45 rad/s，其余分量须为零 |
| `/wheel_arm/arm_jog` | `arm_yaw, shoulder, elbow, wrist_pitch, wrist_yaw, wrist_roll` 任意子集，速度限 ±0.45 rad/s。仅消费速度，不接收位移目标 |
| [`/wheel_arm/open_door`](action/OpenDoor.action) | 空目标，约 10 Hz 反馈阶段、仿真耗时、门角、把手角和接触力。结果含成功标志、原因、门角。角度为 rad，力为 N |
| [`/wheel_arm/state`](msg/WheelArmState.msg) | 25 Hz 仿真快照，包括阶段、底盘、轮臂实测与指令、腿部实测及门状态。界面显示角度为度 |
| `/joint_states` | 由 `joint_state_broadcaster` 发布，按名称读取 22 个关节的位置 |

两个手动通道分别按**接收后的墙钟**计时，250 ms 未刷新即清零对应速度。未知或重复关节、长度不匹配、非有限速度等无效消息会清零相应通道。自动动作独占控制权，拒绝并发目标，忽略手动输入。起点不满足条件时目标可先被接收，再以 `ABORTED` 返回原因。停用控制器会中止未完成动作。仿真时钟由每次硬件写入推进 2 ms，和墙钟允许有差异。

## 结构与边界

![独立控制路径和开门判据](../../docs/rsi/wheel_arm/open_door.png)

[官方 Mobile Manipulator 示例](https://leggedrobotics.github.io/ocs2/robotic_examples.html#mobile-manipulator)及其
[轮式模型](https://github.com/leggedrobotics/ocs2/blob/930e3f4438b9e4cb5c191e39280e7307984dbda7/ocs2_robotic_examples/ocs2_mobile_manipulator/src/dynamics/WheelBasedMobileManipulatorDynamics.cpp)
提供了建模参考。本包直接调用 OCS2 的 `GaussNewtonDDP_MPC` 和 `MPC_MRT_Interface`，针对这条六轴链实现运动学和代价。原四足 OCS2、guide、RL 状态机及其控制话题保持独立。

1. [场景生成](../../scripts/rsi/door/model.py)读取[原厂 AS2-W](../../descriptions/unitree/as2w_description/README.md)的关节树、质量、惯量和执行器力矩上限。底盘自由运动，12 个腿关节由仿真内的 PD 伺服保持支撑姿态。附加的六轴臂和倒 L 形压头为实验模型。[显示网格](../../scripts/rsi/door/arm_visual.py)按各关节的局部坐标生成，供 MuJoCo 画面和 URDF 共用。转台、臂壳和腕部法兰随关节实测角运动。碰撞计算仍用简化几何，压头的两个接触面与显示垫片对齐。
2. [仿真硬件](src/MujocoSystem.cpp)与[控制器](src/DoorController.cpp)分别由 pluginlib 加载。控制器只申请四个 `*_foot/velocity` 和六个臂关节 `position`，顺序见[接口表](include/ocs2_wheel_arm_controller/Interfaces.h)。不加载原控制器、不订阅 `/control_input`、不连 Unitree DDS。
3. [MPC](src/MobileMpc.cpp)用平面位置、航向和六个关节角组成九维状态，用前向速度、偏航速度和六个关节速度组成八维输入。跟踪世界系工具位置、旋转和参考姿态，含输入代价、软限位与输出硬限幅。预测 0.4 s，RK4 积分，每 20 ms 求解一次 iLQR，最多两次迭代。求解在仿真更新线程同步执行，没有硬实时保证。
4. [开门动作](src/DoorTask.cpp)根据已知几何、仿真位姿、门角、把手角与接触量推进。手动驾驶使用[四轮滑移补偿](include/ocs2_wheel_arm_controller/ManualDrive.h)。自动驾驶使用 MPC 反馈和差速换算。关节速度按伺服周期积分，限制对实测角的跟踪误差。轮速指令上限为 7 rad/s。
5. [门和把手](../../scripts/rsi/door/model.py)均无驱动器。把手和闩杆固连，下压后闩杆绕开门框挡块。门扇靠接触转动，铰链有阻尼和摩擦。没有直接写门角、解锁指令或定时解锁。额外碰撞、过载、接近超时、缺把手、推不动或仿真时间异常均可中止动作。

**本实验只面向仿真。** 门、把手和压头几何相配，使用可测的仿真状态。未接入真机、视觉找门、通用夹爪抓握、主动轮腿平衡、向后拉门或穿门。碰撞检测是接触后的保护，不能保证任意初态无碰撞。停止与力阈值均不能用作真机安全保证。

## 构建与依赖

与仓库默认 12 包分开构建，`scripts/build.sh` 和 `scripts/env.sh` 都不需要改动。已在 WSL2 Ubuntu 22.04、GCC 11、Python 3.10、ROS 2 Humble、MuJoCo 4.2.0 上验证。新工作区先完成[默认环境准备](../../docs/quickstart.md)，确保 `build/conan` 有 MuJoCo 的 CMake 配置。编译还使用 Eigen3、Boost、OpenMP、ament、ros2_control、control_msgs 和 curl。脚本使用 Python 3 和 NumPy。

```bash
bash scripts/build_wheel_arm.sh
source scripts/wheel_arm_env.sh
```

- [构建脚本](../../scripts/build_wheel_arm.sh)首次下载上游 [OCS2 固定版本](https://github.com/leggedrobotics/ocs2/tree/930e3f4438b9e4cb5c191e39280e7307984dbda7)，核对 SHA-256。只在私有解包目录补 GCC 11 所需的 `<cstddef>` 和 `std::size_t`。编译 `ocs2_thirdparty/core/oc/mpc/qp_solver/ddp`，无需向系统安装 OCS2 或启用原四足控制器。离线时将 `OCS2_ARCHIVE` 指向同一 codeload 压缩包。
- 产物默认在 `build/rsi/door/`。构建前可先 `export WHEEL_ARM_BUILD_DIR=/绝对路径` 将依赖、构建、安装和默认录像目录放到另一块盘，后续终端也要使用相同设置。常规运行可用 `--out` 单独指定新的输出目录。内存不足时设置 `WHEEL_ARM_JOBS=1`。修改控制器、场景生成器、机械臂外观或原厂 URDF 后，运行入口会重新构建。切换 Webots / EGL 环境后请显式重建。
- GUI 使用 PyQt5、EGL 和 OpenGL，WSL 下需要 WSLg。录像另用 Pillow、FFmpeg、DejaVu 和 Droid Sans Fallback 中文字体。缺少图形环境仍可用 `--demo`、`--ros`、`--suite`。
- Webots 复核需本机 Linux Webots R2025a，默认路径 `/usr/local/webots`。非标准安装请在构建和运行前设置 `WEBOTS_HOME`。该入口用本地 IPC，`WHEEL_ARM_WEBOTS_PORT` 默认 18743。它独立做物理复核，手动面板和 ROS 2 插件使用 MuJoCo。
- [轮臂环境](../../scripts/wheel_arm_env.sh)支持 bash 和 zsh。设置 `ROS_LOCALHOST_ONLY=1`，`ROS_DOMAIN_ID` 默认为 71，可在两个终端预先设置相同的 `WHEEL_ARM_DOMAIN_ID`。结束后在新的终端运行原 Go2 脚本，避免沿用本实验的域和库路径。

## 复测

在仓库根目录依次运行。每次试验默认在 `build/rsi/door/runs/` 下新建目录，或用 `--out` 指定还不存在的目录。测试按钮的命令会打开实窗。不要同时运行多个仿真进程。

```bash
bash scripts/build_wheel_arm.sh
source scripts/wheel_arm_env.sh
ctest --test-dir build/rsi/door/build --output-on-failure
python3 -m pytest -q scripts/rsi/door/test_experiment.py
bash scripts/run_wheel_arm.sh --ros-smoke
WHEEL_ARM_ROS_TEST=1 python3 -m pytest -q -s scripts/rsi/door/test_action.py
WHEEL_ARM_GUI_TEST=1 python3 -m pytest -q -s scripts/rsi/door/test_panel.py
bash scripts/run_wheel_arm.sh --suite
bash scripts/run_wheel_arm.sh --webots
```

最后两条可分别加 `--seed 20270101`，仅更换 24 组保留场景。详见[验收判据、对照与完整结果](../../docs/rsi/wheel_arm.md)。
