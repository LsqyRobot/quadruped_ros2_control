# Quadruped ROS2 Control

**v0.0.1 · WSL2 / Ubuntu 22.04 · ROS2 Humble · MuJoCo**

这是 [`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control)
的 fork。当前 `v0.0.1` 分支的目标很明确：先把 **Unitree Go2 的 MuJoCo 仿真闭环**
在 WSL2 + ROS2 Humble 下真正跑通，并把环境安装、构建、启动和验收全部脚本化，作为
后续适配更多机型和仿真器的基线。

> **v0.0.1 状态**：Go2 的 `unitree_mujoco` 仿真、`ros2_control` 硬件接口、
> `unitree_guide_controller`、`keyboard_input`、RViz2 均已在本机实测通过；
> 自动端到端验收 **20 / 20 PASS**。
>
> 本次只验收 **Go2 + MuJoCo + unitree_guide_controller** 这一条路线。
> 仓库里保留的 **OCS2 / RL / Gazebo / 其他机型** 尚未在 v0.0.1 中适配和验收，
> 请不要把它们当作已可用功能。
>
> 版本摘要见 [version.txt](version.txt)；未完成与未解决问题见 [todo.md](todo.md)。

<p align="center">
  <img src="docs/images/v0.0.1-01-passive.webp" width="32%" alt="Go2 PASSIVE">
  <img src="docs/images/v0.0.1-02-fixed-stand.webp" width="32%" alt="Go2 FIXEDSTAND">
  <img src="docs/images/v0.0.1-03-trotting.webp" width="32%" alt="Go2 TROTTING">
</p>
<p align="center"><sub>实测截图（WSLg 窗口，2026-12-25）：PASSIVE → FIXEDSTAND → TROTTING</sub></p>

## 1. v0.0.1 能做什么

| 能力 | 状态 |
|---|---|
| WSL2 Ubuntu 22.04 + ROS2 Humble 环境适配 | ✅ 已验证 |
| `unitree_mujoco` 中加载 Go2 场景（MuJoCo 3.3.3，WSLg 窗口） | ✅ 已验证 |
| `hardware_unitree_sdk2` + `ros2_control`（1000 Hz controller manager，200 Hz 控制器） | ✅ 已验证 |
| `unitree_guide_controller`：PASSIVE → FIXEDSTAND → TROTTING → FIXEDSTAND | ✅ 已验证 |
| `/joint_states`、`/imu_sensor_broadcaster/imu`、IMU、足端力与里程计状态接口 | ✅ 已验证 |
| `keyboard_input` 真实键盘节点遥控（伪终端自动化测试） | ✅ 已验证 |
| RViz2 默认启动可视化（`use_rviz:=true`）与无头启动（`use_rviz:=false`） | ✅ 已验证 |
| 一键环境安装 / 构建 / 运行 / 自动验收脚本 | ✅ 已提供 |
| Go1 / A1 / Aliengo / B2 / Lite3 / X30 / Cyberdog / MagicDog / ANYmal C | ⚠️ 仅保留描述包，未接入验证 |
| OCS2、RL、Gazebo、真实机器人 | ⚠️ 未在 v0.0.1 适配/验收 |

上述截图对应的操作就是本 README 的 Quick Start；验收细节与原始结果见
[`docs/validation/v0.0.1/`](docs/validation/v0.0.1/README.md)。

## 2. 环境与架构

### 2.1 已验证的环境

| 项 | 版本 / 说明 |
|---|---|
| 系统 | Windows 11 + WSL2，Ubuntu 22.04.5 LTS（内核 `6.6.87.2-microsoft-standard-WSL2`） |
| ROS2 | Humble，`/opt/ros/humble`（原生安装，`ros-humble-desktop`） |
| ros2_control | `controller_manager` 2.54.4，`controller_interface` / `hardware_interface` 2.52.0 |
| 广播器 | `joint_state_broadcaster` 2.54.1，`imu_sensor_broadcaster` 2.54.1 |
| 其他 | `xacro` 2.1.1，`rviz2` 11.2.30，GCC 11.4，CMake 3.22.1，Python 3.10.12 |
| MuJoCo C++ SDK | 3.3.3 → `/opt/mujoco` |
| `unitree_sdk2` | `be1afa825809fab7b0f1ebd42db6c25a6e080cdb` → `/opt/unitree_robotics` |
| `unitree_mujoco` | `ace942311ffef188d6ce15fc6728a1aafceeba63` → `~/quadruped_deps/unitree_mujoco` |
| ROS2 RMW | `rmw_fastrtps_cpp`（FastDDS，`scripts/env.sh` 默认设置） |
| Unitree DDS | unitree_sdk2 自带 CycloneDDS；仿真用 `interface=lo`，`domain_id=1` |
| 显示 | WSLg（`DISPLAY=:0`）；本机 OpenGL 4.1（WSLg D3D12 / Intel UHD 770） |

> 上游默认分支面向 ROS2 Jazzy；**本分支为 Humble 回移**，不要在同一工作区混用
> Jazzy。`scripts/setup_env.sh` 的 apt 依赖以 Ubuntu 22.04 为准。

### 2.2 数据流与两套 DDS

```text
终端 A：unitree_mujoco (MuJoCo 3.3.3 + unitree_sdk2 的 Go2Bridge)
    │  CycloneDDS：lo，domain_id=1
    │  rt/lowstate ↑        rt/lowcmd ↓         rt/sportmodestate ↑
    ▼
终端 B：ros2_control_node (ros2_control / FastDDS)
    ├─ hardware_unitree_sdk2 : HardwareUnitree (SystemInterface 插件)
    ├─ unitree_guide_controller
    ├─ joint_state_broadcaster → /joint_states
    ├─ imu_sensor_broadcaster  → /imu_sensor_broadcaster/imu
    ├─ robot_state_publisher   → /robot_description, /tf
    └─ rviz2（可选，use_rviz:=true）
终端 C：keyboard_input ── /control_input (control_input_msgs/Inputs) ──▶ unitree_guide_controller
```

- **Unitree 侧**：`unitree_mujoco` 的 `Go2Bridge` 与 `hardware_unitree_sdk2` 通过
  Unitree SDK2 的 `rt/lowstate`、`rt/lowcmd`、`rt/sportmodestate` 通信，使用
  **CycloneDDS**，参数是 `interface=lo`、`domain_id=1`。`unitree_mujoco/simulate/config.yaml`
  与 `go2_description/xacro/ros2_control.xacro`（默认 `domain=1`、`network_interface=lo`）
  必须一致。
- **ROS2 侧**：进程内同时链接了 unitree_sdk2 的 CycloneDDS 与 ROS2 的 FastDDS，
  因此本分支固定使用 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`。**不要**在该控制器进程中
  把 ROS2 RMW 换成 `rmw_cyclonedds_cpp`（会与 unitree_sdk2 自带的 CycloneDDS 冲突或
  重复）。
- ROS2 自身的 domain 与 Unitree DDS 的 domain 1 无关：手工运行默认使用 ROS2 domain 0，
  自动验收脚本使用 domain 42 以隔离已有 ROS2 节点。

## 3. Quick Start（WSL2 + ROS2 Humble）

### 3.1 前置条件

- Windows 11 的 **WSL2 + WSLg**（或可用的 X server）；本分支需要能打开 MuJoCo 窗口。
- Ubuntu 22.04 WSL 发行版，**已安装 ROS2 Humble**（`/opt/ros/humble/setup.bash` 存在；
  推荐 `ros-humble-desktop`）。`setup_env.sh` 不负责首次安装 ROS2 本身。
- 普通用户可 `sudo`（安装 apt 包、写 `/opt` 与 ldconfig）。
- 网络可访问 GitHub 与 `packages.ros.org` / 镜像源。
- 本仓库放在 `~/quadruped_ros2_control`（默认路径；不是这个路径也能用，
  脚本会按自身位置定位仓库）。

```bash
cd ~/quadruped_ros2_control
git checkout v0.0.1
```

### 3.2 安装外部依赖（一次性）

```bash
bash scripts/setup_env.sh
```

脚本可重复运行，大致做这些事：

1. 通过 apt 安装/补齐 ROS2 Humble 包（`controller_manager`、广播器、`xacro`、RViz2 等）
   和 C++ 构建依赖（glfw/X11 头文件、yaml-cpp、Boost program_options、fmt 等）。
2. 克隆并固定版本：`unitree_sdk2@be1afa8`、`unitree_mujoco@ace9423` 到
   `~/quadruped_deps/`。可用 `QUADRUPED_DEPS_ROOT` 改根目录。
3. 安装 `unitree_sdk2` 到 `/opt/unitree_robotics`，下载官方 **MuJoCo 3.3.3** C++
   SDK 到 `/opt/mujoco`，并补齐官方二进制包缺失的 CMake package 文件。
4. 给 `unitree_mujoco` 应用 MuJoCo 3.3.3 的编译兼容补丁
   (`mjDSBL_ISLAND` → `mjENBL_ISLAND`) 并编译 `simulate/build/unitree_mujoco`。
5. 写入 `simulate/config.yaml` 的 Go2 默认配置（`lo`、`domain_id=1`、无手柄）。
6. 写入 `/etc/ld.so.conf.d/00-quadruped_ros2_control.conf`，确保加载的是 `/opt` 下
   本次安装的库（本机原先 `/usr/local` 有旧版 unitree_sdk2 / MuJoCo 3.3.5，脚本不会
   删除它们）。

安装位置：

| 路径 | 内容 |
|---|---|
| `/opt/unitree_robotics` | unitree_sdk2 headers、`libunitree_sdk2.a`、`libddsc.so*`、CMake config |
| `/opt/mujoco` | MuJoCo 3.3.3 headers、`libmujoco.so.3.3.3`、CMake config |
| `~/quadruped_deps/unitree_sdk2` | SDK 源码（固定 commit） |
| `~/quadruped_deps/unitree_mujoco` | 仿真器源码与 `simulate/build/unitree_mujoco` |

### 3.3 构建

```bash
bash scripts/build.sh
```

等价的手工命令：

```bash
source /opt/ros/humble/setup.bash
cd ~/quadruped_ros2_control
colcon build --symlink-install \
  --packages-up-to unitree_guide_controller hardware_unitree_sdk2 keyboard_input go2_description
```

会构建 6 个包：`control_input_msgs`、`controller_common`、`unitree_guide_controller`、
`hardware_unitree_sdk2`、`keyboard_input`、`go2_description`。`build/`、`install/`、
`log/` 都在 `.gitignore` 中。

### 3.4 启动仿真（三个终端）

每个终端先进入仓库目录（脚本会自动 `source` 环境和 `install/setup.bash`）：

**终端 A — MuJoCo 仿真器**

```bash
cd ~/quadruped_ros2_control
bash scripts/run_mujoco.sh
```

出现 **“MuJoCo : go2 scene”** 窗口即可（Go2 初始为俯卧状态）。
看到 `MuJoCo version 3.3.3`、`Mujoco data is prepared` 说明加载成功。

**终端 B — ROS2 控制栈 + RViz**

```bash
cd ~/quadruped_ros2_control
bash scripts/run_control.sh
# 无头 / 不需要 RViz 时：
# bash scripts/run_control.sh use_rviz:=false
# 或：USE_RVIZ=false bash scripts/run_control.sh
```

等 spawner 依次加载完：

```
joint_state_broadcaster     ... active
imu_sensor_broadcaster      ... active
unitree_guide_controller    ... active
```

可另开终端确认：`source scripts/env.sh && ros2 control list_controllers`。

**终端 C — 键盘控制**

```bash
cd ~/quadruped_ros2_control
bash scripts/run_keyboard.sh
```

按下面的顺序操作，Go2 就会站起来并小跑：

1. `2` → 等约 **2 秒** → `2`：PASSIVE → FIXEDDOWN → FIXEDSTAND。
2. `4`：进入 TROTTING。
3. 连按 `W` 若干次加速（每次使 `ly` 增加 0.05，最大目标速度约 0.4 m/s）；`S` 减速；`A/D` 横向；
   `J/L` 转向。
4. 空格：速度清零（停止平移/转向）。
5. `2`：TROTTING → FIXEDSTAND；`1`：回到 PASSIVE。

> 松键后速度指令会保留（这是上游键盘节点的设计），所以停止请按空格或 `2`。
> 第一次 `2` 后若时机太早，第二次 `2` 可能被忽略；等约 2–3 秒再按即可。

停止：在终端 A/B/C 分别 `Ctrl+C`；MuJoCo 窗口也可以直接关闭。若后台仍有残留，
见“常见问题”的清理命令。

### 3.5 不用脚本的等价命令

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh                       # ROS2 Humble + install + FastDDS + /opt 库路径
ros2 launch unitree_guide_controller mujoco.launch.py \
  pkg_description:=go2_description use_rviz:=false
```

`run_mujoco.sh` 实际执行：

```bash
cd ~/quadruped_deps/unitree_mujoco/simulate
./build/unitree_mujoco -r go2 -n lo -i 1
```

## 4. 目录与脚本

```text
controllers/unitree_guide_controller/   Unitree Guide FSM 控制器（本次主线）
hardwares/hardware_unitree_sdk2/        ros2_control SystemInterface <-> unitree_sdk2
descriptions/unitree/go2_description/   Go2 xacro / mesh / 控制参数 / RViz 配置
commands/keyboard_input/                键盘遥控节点（/control_input）
commands/control_input_msgs/            Inputs 消息定义
libraries/controller_common/            FSM 基类与公共接口
scripts/
  env.sh                                source 后激活 Humble + 工作区 + FastDDS + /opt 库
  setup_env.sh                          apt / SDK2 / MuJoCo / unitree_mujoco 安装（可重入）
  build.sh                              构建 MuJoCo 核心 6 包
  run_mujoco.sh                         启动 unitree_mujoco（Go2, lo:1）
  run_control.sh                        启动 controller_manager + 控制器 + 广播器 + RViz
  run_keyboard.sh                       启动真实 keyboard_input 节点
  verify_mujoco_sim.sh / .py            自动端到端验收（启停 + 20 项检查 + 里程计探针）
  tools/sportmode_probe/                只读 rt/sportmodestate DDS 探针（验收用）
  patches/unitree_mujoco_mujoco_3.3.3.patch
  patches/mujoco-3.3.3-cmake/           MuJoCo 二进制包缺失的 CMake config
docs/validation/v0.0.1/                 本次验收摘要、日志和复现步骤
docs/images/                            实测截图
```

`source scripts/env.sh` 适合在交互终端里单独使用：它支持 bash 和 zsh，自动设置
`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`（仅当尚未设置时）、`LD_LIBRARY_PATH`
（`/opt/mujoco/lib`、`/opt/unitree_robotics/lib` 优先）以及 `DISPLAY` 回退。

## 5. 自动验收

```bash
cd ~/quadruped_ros2_control
bash scripts/verify_mujoco_sim.sh
```

脚本会自行：

1. 检查没有其他 `unitree_mujoco` 在运行（Unitree domain 1 不能同时开两个实例）。
2. 启动 MuJoCo 和 `use_rviz:=false` 的 ROS2 控制栈，等待三个控制器 active。
3. 通过 `/control_input` 发送 FSM 指令，完成
   PASSIVE → FIXEDDOWN → FIXEDSTAND → TROTTING → FIXEDSTAND。
4. 采样 `/joint_states`、`/imu_sensor_broadcaster/imu` 和
   `rt/sportmodestate`（只读探针），检查姿态、关节运动、实际位移和日志顺序。
5. 结束后回收自己启动的全部进程；日志与 `summary.json` 写入
   `build/verify_v001/`。

最近一次结果（2026-12-25 23:44 CST，20/20 PASS，耗时约 35 s）：

| 指标 | 实测 |
|---|---|
| `/joint_states` → 24.9 Hz，IMU → 23.9 Hz | 通过（阈值 > 20 Hz） |
| 初始俯卧基座高度 → FIXEDSTAND 高度 | `z 0.117 → 0.386 m`；pitch `−0.030 rad` |
| 12 个关节的 FIXEDSTAND 姿态 | 全部在 `stand_pos` 容差内；平均 \|q̇\| = 0.085 rad/s |
| TROTTING 步态运动 | 平均 \|关节速度\| = 1.233 rad/s（阈值 > 0.5） |
| 小跑前进位移 | **+0.359 m**（dx `+0.358`，dy `+0.021`）；trot 后 `z = 0.398 m` |
| 返回 FIXEDSTAND | 12 关节再次满足站立姿态；`z = 0.390 m` |
| 控制器 / 日志 | 三个控制器 active；无 FATAL；FSM 五段顺序正确；主进程存活 |

另外手工验证了默认 RViz 启动（`rviz2` + Go2 模型可见，见
[`docs/images/v0.0.1-04-rviz-fixed-stand.png`](docs/images/v0.0.1-04-rviz-fixed-stand.png)）
以及**真实 `keyboard_input` 节点**：经伪终端发送 `2, 2, 4, W×10, Space, 2` 后，
FSM 按预期切换，里程计从 `[-0.080, 0.000, 0.117]` 到 `[+0.620, +0.024, +0.390]`
（前进约 0.700 m）。

完整指标、日志和截图说明见 [`docs/validation/v0.0.1/README.md`](docs/validation/v0.0.1/README.md)。
验收脚本使用 `ROS_DOMAIN_ID=42`（`QUADRUPED_VERIFY_ROS_DOMAIN_ID` 可覆盖），
请先停掉自己手工启动的 `unitree_mujoco`。

## 6. v0.0.1 相对上游的改动

基于上游 `main@5434c58`，保留其 main 分支的 Go2 模型与 `hardware_unitree_sdk2`
路线，主要改动：

- **ROS2 Humble 兼容回移**
  - `LoanedCommandInterface::set_value()` 在 Humble 返回 `void`：去掉 7 个文件中 41 处
    `std::ignore = ...set_value(...)`。
  - `LoanedStateInterface` 无 `get_optional()`：4 个文件 18 处改为 `get_value()`。
  - `hardware_unitree_sdk2`：`CallbackReturn` 限定到 `hardware_interface::`，
    `get_logger()` 改为 `rclcpp::get_logger("hardware_unitree_sdk2")`；补
    `package.xml` 依赖；修正 CMake 导出变量、`ARCHIVE DESTINATION ib` → `lib`，
    并内置 `/opt/unitree_robotics` 的 SDK 查找回退。
  - `controller_common`：修正未定义的 `ament_export_dependencies` 变量。
- **启动与验收**
  - `mujoco.launch.py` 新增 `use_rviz` 启动参数（默认 `true`；`use_rviz:=false` 或
    `USE_RVIZ=false` 可无头启动）；原有 `~/robot_description` 订阅方式保持不变。
  - 新增 `scripts/`：环境安装、构建、运行、只读里程计探针和自动验收。
  - `scripts/patches/`：MuJoCo 3.3.3 编译兼容补丁；官方 MuJoCo 二进制包缺少的
    CMake config。
  - `.gitignore` 增加 colcon 产物与 Python 缓存。
  - 重写本 README，新增 `docs/validation/v0.0.1/` 实测记录和 `docs/images/` 截图。
- **未改动/未验收**：OCS2、RL、Gazebo、qpoases、joystick 输入包、其他机型的描述包。

## 7. 常见问题（Troubleshooting）

**`ros2: command not found` / `ROS_DISTRO` 为空**
先 `source scripts/env.sh`（或 `source /opt/ros/humble/setup.bash` + `source install/setup.bash`）。

**`setup_env.sh` 报找不到 `/opt/ros/humble`**
先安装 ROS2 Humble（Ubuntu 22.04 对应 Humble），再重跑脚本。不要安装 Jazzy 到本发行版。

**`unitree_mujoco` 编译报 `mjDSBL_ISLAND`/`mjENBL_ISLAND`**
这是固定版本 `ace9423` 与 MuJoCo 3.3.3 的已知兼容点。用 `bash scripts/setup_env.sh`
会自动应用仓库里的 `scripts/patches/unitree_mujoco_mujoco_3.3.3.patch`；手工构建时需
先 `git -C ~/quadruped_deps/unitree_mujoco apply .../scripts/patches/...patch`。

**`find_package(mujoco)` 失败**
官方 MuJoCo 3.3.3 二进制 tar 没有 CMake config；运行 `setup_env.sh` 会把仓库里的
`scripts/patches/mujoco-3.3.3-cmake/` 安装到 `/opt/mujoco/lib/cmake/mujoco/`。
不要在 CMake 中误用 `/usr/local` 的旧 MuJoCo 3.3.5；构建后检查
`unitree_mujoco` 的 `ldd` 应指向 `/opt/mujoco/lib/libmujoco.so.3.3.3`。

**窗口/进程启动成功，但 WSLg 下用 `xwd`/`scrot` 截图是黑的**
WSLg 的 XWayland 下 XGetImage 抓不到 GL 帧缓冲，并不代表窗口未显示。Windows 侧
WSLg 窗口可见即可；本次截图来自 Windows 侧 CUA 捕获。`xwininfo -root -tree`
可看到标题为 `MuJoCo : go2 scene` 的窗口。

**`selected interface "lo" is not multicast-capable: disabling multicast`**
回环网卡上的预期提示，不影响仿真。`No real-time kernel detected` / FIFO scheduling
警告同样不是错误；本分支未配置 PREEMPT_RT 实时内核，仅做功能验收。

**controller spawner 报 “already loaded” / 配置失败，或找不到 `/controller_manager`**
通常是上一轮 `ros2 launch` 没有完全退出，同一个 controller_manager 节点残留。先在各终端 `Ctrl+C`，等几秒；必要时查看并结束残留（只处理确认属于本次测试的进程）：

```bash
pgrep -af 'ros2 launch unitree_guide_controller|ros2_control_node|unitree_mujoco|rviz2'
kill -INT <PID>                       # 对确认属于本次测试的 ros2 launch / ros2_control_node
pkill -TERM -x unitree_mujoco         # MuJoCo 窗口/进程的兜底清理
```

**有两个 MuJoCo 实例 / 收不到状态**
Unitree DDS 的 `domain_id` 固定用 1（`lo`）。同一 domain 同时开两个
`unitree_mujoco` 会互相抢话题；`verify_mujoco_sim.sh` 会主动拒绝这种情况。
只保留一个仿真器，或同时修改 `simulate/config.yaml` 和
`go2_description/xacro/ros2_control.xacro` 中的 domain/interface。

**键盘似乎没反应 / 机器人一直按旧速度走**
`run_keyboard.sh` 需要在前台交互终端运行，且接受单字符输入（不是行输入）。
每次 `W/S/A/D` 只把归一化输入改变 0.05，需要连续按几次；松键后速度保留，按 **空格** 归零；
模式切换（`2`、`4`）后等待约 2 秒再操作。

**验证脚本说已有 `unitree_mujoco` 在运行**
脚本需要独占仿真器/Unitree domain 1。先关闭手工仿真（或 `pkill -TERM -x unitree_mujoco`）
再运行 `bash scripts/verify_mujoco_sim.sh`。

## 8. 后续规划

v0.0.1 是可复现的基线，后续在这个分支上继续适配：

- **更多机型**：仓库中已有的 Go1、A1、Aliengo、B2、Lite3、X30、Cyberdog、MagicDog、
  ANYmal C 描述包逐台接入 MuJoCo / 其他仿真器并留下同样格式的验证记录。
- **更多仿真器**：Gazebo（现有可选包）、Isaac Sim 等；先补齐各自的依赖与启动脚本。
- **更多控制器**：OCS2、RL（需要额外依赖/模型），保留各自可选、独立构建的边界。
- **真实机器人**：Go2 SDK2 硬件参数（domain / network interface）与安全检查；
  目前只建议在仿真中验证。

## 9. 参考与许可

- 上游仓库：[legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)；
  fork：[LsqyRobot/quadruped_ros2_control](https://github.com/LsqyRobot/quadruped_ros2_control)
- 仿真器：[legubiao/unitree_mujoco](https://github.com/legubiao/unitree_mujoco)
- SDK：[unitreerobotics/unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)
- [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) 3.3.3
- 控制器来源：[unitreerobotics/unitree_guide](https://github.com/unitreerobotics/unitree_guide)，
  以及 [legged_control](https://github.com/qiayuanl/legged_control)、
  [rl_sar](https://github.com/fan-ziqi/rl_sar) 等参考项目。

本仓库代码遵循根目录 [LICENSE](LICENSE)（Apache-2.0）；第三方代码、模型与外部依赖的
许可与归属见 `LICENSES/`、各上游仓库及其许可证。原始论文与项目引用见上游 README。

---

**验证日期**：2026-12-25 · **分支**：`v0.0.1` · **基线**：上游 `main@5434c58`
· **自动验收**：20/20 PASS · **验收详情**：[`docs/validation/v0.0.1/`](docs/validation/v0.0.1/README.md)
