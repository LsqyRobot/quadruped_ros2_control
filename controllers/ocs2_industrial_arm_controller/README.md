# 用 OCS2 控制 UR5 和 ABB IRB 120

在固定工作台上试用经典款 UR5 和 ABB IRB 120-3/0.58。两台机械臂共用一个六轴控制器，分别使用上游关节、惯量和网格。默认运行本地仿真，窗口没有真实机器人接口。已有 [AS2-W 轮臂开门](../ocs2_wheel_arm_controller/README.md)、Go2 和原四足 OCS2 都有各自的入口。

![UR5 与 ABB 的实测工具轨迹、坐标和跟踪误差](../../docs/rsi/industrial_arms/overview.jpg)

[观看或下载双臂同屏演示（MP4，12.84 秒，1080p）](../../docs/rsi/industrial_arms/UR5_ABB_OCS2.mp4)。虚线表示目标，绿线表示仿真实测轨迹。两台机械臂分别跟踪适合各自工作空间的 8 字曲线。

## 先动一下

在本仓库已经配置好 ROS 2 Humble 和 Conan MuJoCo 4.2 的 WSL 工作区运行。右上角可切换机型。先点 **空间 8 字**，看绿色实测轨迹沿虚线前进。按 **空格** 或 **Esc** 停止跟踪，伺服会保持当前位置。

```bash
bash scripts/run_industrial_arm.sh --robot ur5
bash scripts/run_industrial_arm.sh --robot irb120
```

![ABB 实时操作面板](../../docs/rsi/industrial_arms/panel.png)

- **末端微调** 在基座坐标系沿 X、Y、Z 平移或绕对应轴旋转。面板显示 `tool0` 的位置和 RPY，旋转按钮对当前姿态左乘增量。RPY 在 ±180° 处可能换符号。
- **关节点动** 按关节链顺序调整 J1 至 J6。点击一次走一个步长，可以直接输入步长。新目标通过检查后会打断旧目标，从当前实测状态继续。
- **回到初始姿态** 通过 OCS2 驱动回位。**重置仿真** 则重新创建模型，清零仿真时间和求解数。换机型也会重置。
- 鼠标拖动画面旋转，滚轮缩放。**正视轨迹** 沿基座 X 轴看 YZ 平面。画圆和 8 字从当前姿态开始，若提示不可达、预计速度过大或有碰撞，可先回到初始姿态再试。

## 脚本控制

```bash
# 同一个工具增量依次作用于两台机械臂。单位依次为 mm、mm、mm、度、度、度
bash scripts/run_industrial_arm.sh --robot both --move 10 40 -15 5 0 8

# 绝对关节角，单位为度。分别让 J1 从初始位置转动 10 度
bash scripts/run_industrial_arm.sh --robot ur5 --joints -2 -90 98 -98 -90 0
bash scripts/run_industrial_arm.sh --robot irb120 --joints 10 10 10 0 45 0

# 无窗口仿真和同屏录像
bash scripts/run_industrial_arm.sh --robot both --demo --shape circle
bash scripts/run_industrial_arm.sh --robot both --demo --shape eight --video
```

每次调用从初始姿态开始。`--move` 在 `base_link` 中给出平移和固定轴 XYZ 旋转增量，单次平移模长上限 400 mm，旋转合角上限 90°。曲线接受 `--scale` 和 `--duration`，还要通过关节角、速度和接触检查。两款臂的默认曲线尺寸不同。

## 下载、存放与复现

默认目录为 `build/rsi/industrial_arms`。换盘时在首次构建前设置 `ARM_LAB_DIR`。共用 OCS2 前缀位于 `build/rsi/door/deps/install`，也可以指定 `ARM_OCS2_PREFIX`。自定义两者时都应使用绝对路径。

```bash
# E 盘已挂载时可用。已通过软链接迁移工作目录的机器无需重复设置
export ARM_LAB_DIR=/mnt/e/IsaacLab/OCS2-Arms
bash scripts/run_industrial_arm.sh --models
bash scripts/build_industrial_arm.sh
ARM_LAB_OFFLINE=1 bash scripts/run_industrial_arm.sh --robot both --suite
bash scripts/run_industrial_arm.sh --robot both --webots
```

启动脚本会按需构建。项目基本环境见[构建说明](../../docs/build_test.md)。额外使用 `curl`、`ros-humble-xacro`、`ros-humble-kdl-parser`、`ros-humble-urdf`、`pybind11-dev`、`python3-dev`、`python3-numpy`、`python3-scipy` 和 `python3-collada`。窗口还需 EGL 开发库、`python3-pyqt5` 和可用的 WSLg，录像需 EGL、`python3-pil`、FFmpeg、DejaVu 和 Droid Sans Fallback 字体。Webots 复核可选，使用 WSL 内的 R2025a。运行脚本禁用 Python 用户目录，避免混用系统 SciPy 和个人训练环境的 NumPy。

| 目录 | 文件用途 |
|---|---|
| `sources/` | [固定版本清单](../../scripts/rsi/industrial_arms/assets.lock.json)对应的 Xacro、参数、网格与许可。下载后先核对 SHA-256 再展开。校验失败会停止，请保留被改过的文件并移走后再下载 |
| `models/{ur5,irb120}/` | 每款包含相对路径 URDF、上游网格、`scene.xml` 动力学场景、`view.xml` 显示场景、来源和许可证。旁边的同名 ZIP 可复制到其他路径后完整解压 |
| `runs/` | 按时间分目录记录目标、实测、求解耗时、限幅和误差。MuJoCo 试验包含 CSV、NPZ 和 JSON |
| `videos/` | 通过验收后用实测关节按仿真时间重绘的 H.264 视频及预览图 |

`ARM_LAB_OFFLINE=1` 控制模型下载。首次构建还需要现成的私有 OCS2 前缀或已缓存的 OCS2 源码包。只想要模型可以单独执行 `--models`。本包有 `COLCON_IGNORE`，不会被默认 Go2 构建或控制器管理器自动加载。

## 可选 ROS 2 接口

两个终端用同一工作区。在第二个终端用子 shell 限定环境作用域。默认域为 72，可在两侧设置相同的 `ARM_DOMAIN_ID`。两个进程必须共用同一台机器的共享内存。

```bash
# 终端一
bash scripts/run_industrial_arm.sh --robot ur5 --ros

# 终端二
(
  source scripts/industrial_arm_env.sh
  ros2 topic pub --once /industrial_arm/ur5/command std_msgs/msg/String "{data: eight}"
)
```

| 相对话题 | 消息 | 内容 |
|---|---|---|
| `command` | `std_msgs/String` | 输入 `eight`、`circle`、`stop` 或 `home` |
| `pose_goal` | `geometry_msgs/PoseStamped` | 绝对工具位姿，`frame_id=base_link`，米与单位四元数 xyzw |
| `joint_goal` | `sensor_msgs/JointState` | 六个唯一关节名与弧度位置，按名重排，速度和力矩留空 |
| `joint_states`、`tool_pose` | `sensor_msgs/JointState`、`geometry_msgs/PoseStamped` | 输出实测量，两个消息共用 ROS 时间戳 |
| `status` | `std_msgs/String` | 目标接受、拒绝、完成、停止或故障事件 |

ABB 的前缀为 `/industrial_arm/irb120`。不会访问 `/control_input`、真实机械臂驱动或 Go2 的状态机。专用 [Fast DDS 配置](../../scripts/rsi/industrial_arms/discovery.xml)只启用 SHM 并关闭内置传输。Humble 的 [localhost 处理](https://github.com/ros2/rmw_fastrtps/blob/humble/rmw_fastrtps_shared_cpp/src/participant.cpp)会追加 UDP 和共享内存，因此专用环境将 `ROS_LOCALHOST_ONLY` 设为 0，由 XML 限定传输。请让两侧都使用该环境。

控制原理、量化结果、模型来源、回归命令和适用范围见[试验记录](../../docs/rsi/industrial_arms.md)。
