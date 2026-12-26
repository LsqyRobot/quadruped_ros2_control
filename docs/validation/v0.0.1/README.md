# v0.0.1 验证记录（WSL2 / ROS2 Humble / MuJoCo）


> **v0.0.4 归档清理**：本目录原始 `.log` / `.typescript` 已从 git 移除并被 `.gitignore` 忽略；下文以代码字体出现的日志文件名仅作历史引用，验证结论与摘要保留在 README 与 JSON/stats/measurements 中。

本记录对应 `v0.0.1` 分支在 WSL2 上的首次 MuJoCo 闭环验收：**Unitree Go2 在
`unitree_mujoco` 中，由 `ros2_control` + `unitree_guide_controller` 完成站立、慢速小跑
前进、停止并回到站立**。所有数值均来自本仓库脚本或已保存的日志，不是示意值。

- 验证日期：2026-12-25（Asia/Shanghai）
- 仓库：`/home/lsqy_robot/quadruped_ros2_control`（分支 `v0.0.1`，基于上游 `main@5434c58`）
- 系统：WSL2，Ubuntu 22.04.5 LTS，内核 `6.6.87.2-microsoft-standard-WSL2`
- 显示：WSLg（`DISPLAY=:0`），OpenGL 4.1（WSLg D3D12 / Intel UHD 770）；MuJoCo/RViz 实际窗口均可见

## 1. 环境版本

| 组件 | 版本 / commit |
|---|---|
| ROS2 | Humble（系统现有安装，`/opt/ros/humble`） |
| `ros-humble-controller-manager` | 2.54.4 |
| `ros-humble-controller-interface` / `hardware-interface` | 2.52.0 |
| `ros-humble-joint-state-broadcaster` / `imu-sensor-broadcaster` | 2.54.1 |
| `ros-humble-xacro` | 2.1.1 |
| `ros-humble-rviz2` | 11.2.30 |
| GCC / CMake / Python | 11.4.0 / 3.22.1 / 3.10.12 |
| unitree_sdk2 | `be1afa825809fab7b0f1ebd42db6c25a6e080cdb` → `/opt/unitree_robotics` |
| MuJoCo C++ SDK | 3.3.3 → `/opt/mujoco` |
| unitree_mujoco | `ace942311ffef188d6ce15fc6728a1aafceeba63` → `~/quadruped_deps/unitree_mujoco` |
| ROS2 RMW | `rmw_fastrtps_cpp`（FastDDS） |
| Unitree DDS | unitree_sdk2 自带 CycloneDDS，`interface=lo`，`domain_id=1` |

`unitree_mujoco` 固定 commit 在 MuJoCo 3.3.3 下需要一处符号兼容补丁
（`mjDSBL_ISLAND` → `mjENBL_ISLAND`）；补丁保存在
[`scripts/patches/unitree_mujoco_mujoco_3.3.3.patch`](../../../scripts/patches/unitree_mujoco_mujoco_3.3.3.patch)，
`scripts/setup_env.sh` 会自动应用。补丁说明见下方“环境备注”。

## 2. 自动端到端验收：20 / 20 PASS

复现命令（会自己启动并回收 MuJoCo、`ros2_launch` 和测试节点）：

```bash
cd ~/quadruped_ros2_control
bash scripts/verify_mujoco_sim.sh
```

脚本的完整输出与结果保存在：

- [`summary.json`](summary.json)：20 项检查的逐项结果 + 所有观测指标
- `control.log`：`ros2 launch ... use_rviz:=false` 的日志
- `mujoco.log`：`unitree_mujoco` 的启动日志

最近一次运行的摘要（2026-12-25 23:44 CST，耗时约 35 s）：

| 观测项 | 结果 |
|---|---|
| 控制器 | `joint_state_broadcaster`、`imu_sensor_broadcaster`、`unitree_guide_controller` 全部 `active` |
| 硬件接口 | `UnitreeSystem` 初始化并激活；`network_interface: lo, domain: 1` |
| `/joint_states` 发布率 | 24.9 Hz（测试阈值 > 20 Hz） |
| `/imu_sensor_broadcaster/imu` 发布率 | 23.9 Hz（测试阈值 > 20 Hz） |
| 初始 PASSIVE 基座高度 | z = 0.117 m（俯卧/塌下） |
| 到达 FIXEDSTAND | z = 0.386 m；四腿 12 关节全部在 `stand_pos` 容差内；pitch = −0.030 rad |
| FIXEDSTAND 稳定性 | 平均 \|关节速度\| = 0.085 rad/s（阈值 < 0.25） |
| TROTTING 步态 | 前进阶段平均 \|关节速度\| = 1.233 rad/s（阈值 > 0.5） |
| 小跑前进位移 | +0.359 m（dx = +0.358 m，dy = +0.021 m）；trot 后 z = 0.398 m |
| 回到 FIXEDSTAND | 四腿 12 关节再次全部在 `stand_pos` 容差内；z = 0.390 m |
| FSM 日志顺序 | `passive → fixed down → fixed stand → trotting → fixed stand` |
| 启动日志 | 无 `FATAL`；结束前两个主进程仍存活，脚本随后正常关闭 |

脚本还校验了：controller_manager 收到 `/robot_description`、`use_rviz:=false` 时不启动
RViz、以及控制栈在测试结束时仍存活。全部检查均为 PASS（`summary.json` 中
`"ok": true`、`"failures": []`）。

> 说明：`verify_mujoco_sim.sh` 默认把 **ROS2 domain 设为 42**（`ROS_DOMAIN_ID=42`），
> 避免与另一个终端里默认 domain 0 的 ROS2 会话互相干扰；Unitree DDS 的 domain 1
> 不变。脚本要求当前没有运行中的 `unitree_mujoco`（Unitree domain 1 固定写在 Go2
> xacro 里）；手工启动的仿真需先停掉。

## 3. 默认 RViz 启动 + 真实键盘节点验证

自动验收使用 `use_rviz:=false`；另外单独验证了 README 中的默认路径：

1. 终端 A：`bash scripts/run_mujoco.sh`
2. 终端 B：`bash scripts/run_control.sh`（默认 `use_rviz:=true`）
3. 终端 C：`bash scripts/run_keyboard.sh`

结果：

- `rviz2` 进程正常启动，OpenGL 版本 4.1；`robot_state_publisher` + 3 个控制器 active。
  截图为 [`docs/images/v0.0.1-04-rviz-fixed-stand.png`](../../images/v0.0.1-04-rviz-fixed-stand.png)，
  可见 Go2 站立姿态（Fixed Frame = `base`）。日志见 `manual_control_rviz.log`。
- 用伪终端驱动**真实的 `keyboard_input` 节点**（不是直接伪造控制话题）发送按键：
  `2` → 3 s → `2` → 3 s → `4` → 1 s → `w × 10` → 2.5 s → 空格 → 0.8 s → `2` → 2.8 s。
  实际日志中 FSM 依次切换：
  `passive → fixed down → fixed stand → trotting → fixed stand`。
  键盘节点类型记录见 `manual_keyboard.typescript.log`。
- 键盘测试前后 `rt/sportmodestate` 读数：
  - before：`[-0.080, 0.000, 0.117]` m（见 `manual_odom_before.log`）
  - after：`[+0.620, +0.024, +0.390]` m（见 `manual_odom_after.log`）
  - 对应前进位移约 **0.700 m**，停止后高度 0.390 m。

## 4. 截屏

截图取自 Windows 侧 WSLg 窗口（CUA 截屏），因为 WSLg 的 XWayland 下用 `xwd`/`scrot`
抓 X root 对 GL 帧缓冲会得到黑图（不是窗口没显示）。更多图片在
[`docs/images/`](../../images/)。

| 阶段 | 截图 |
|---|---|
| 初始 PASSIVE（待机姿态） | ![PASSIVE](../../images/v0.0.1-01-passive.webp) |
| FIXEDSTAND（站立） | ![FIXEDSTAND](../../images/v0.0.1-02-fixed-stand.webp) |
| TROTTING（小跑步态中） | ![TROTTING](../../images/v0.0.1-03-trotting.webp) |
| RViz2 默认启动（站立） | ![RViz](../../images/v0.0.1-04-rviz-fixed-stand.png) |

## 5. 环境备注与限制

- **MuJoCo 3.3.3 补丁**：`unitree_mujoco@ace9423` 的 `simulate/src/mujoco/simulate.cc`
  使用了旧宏 `mjDSBL_ISLAND`，MuJoCo 3.3.3 头文件里是 `mjENBL_ISLAND`。不补丁会在编译
  时失败；`scripts/setup_env.sh` 通过 `scripts/patches/unitree_mujoco_mujoco_3.3.3.patch`
  自动应用（重复运行安全）。
- **MuJoCo 3.3.3 CMake 包**：官方二进制 tar 不带 CMake package config；仓库
  [`scripts/patches/mujoco-3.3.3-cmake/`](../../../scripts/patches/mujoco-3.3.3-cmake/)
  按 MuJoCo 3.3.3 的模板补齐了 `mujocoConfig.cmake` 等 4 个文件，
  `scripts/setup_env.sh` 会把它们装到 `/opt/mujoco/lib/cmake/mujoco/`。已通过“清空该
  CMake 目录后重跑 setup 并重新构建 unitree_mujoco”验证可自动恢复。
- **不要误用系统旧版 SDK/MuJoCo**：这台机器原有 `/usr/local` 下的旧 unitree_sdk2
  和 MuJoCo 3.3.5。v0.0.1 的构建与启动显式优先 `/opt/unitree_robotics` 与
  `/opt/mujoco`，并通过 `/etc/ld.so.conf.d/00-quadruped_ros2_control.conf` 与
  `scripts/env.sh` 的 `LD_LIBRARY_PATH` 保证运行时命中 `/opt`。`ldd` 检查可见
  `libddsc.so.0 → /opt/unitree_robotics/lib/...`、`libmujoco.so.3.3.3 → /opt/mujoco/lib/...`。
- **`lo` 的 multicast 警告**是预期的：`selected interface "lo" is not multicast-capable:
  disabling multicast`。`No real-time kernel detected`/FIFO scheduling 警告也不影响本
  次功能验收；若要上实时性能，后续再配置 PREEMPT_RT。
- 本次只验收 `unitree_guide_controller` + `hardware_unitree_sdk2` + `go2_description` +
  `keyboard_input` 的 MuJoCo 路线。**OCS2 / RL / Gazebo / 其他机型未在 v0.0.1 验证**，
  不包含在本记录结论内。
- 以上验证均在本机 WSL2 环境中实际执行；完整脚本、日志与截图已随仓库保存，便于后续在
  新增机型/仿真器上复用同样的验收方式。
