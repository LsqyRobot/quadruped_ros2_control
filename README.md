# Quadruped ROS2 Control — v0.0.6

[`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control) 的 fork。
**Unitree Go2 + WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0 + ros2_control** 控制栈。

当前版本 **v0.0.6** 的重点是 `rl_quadruped_controller`：

- **3 状态 FSM**：`PASSIVE` / `FIXEDDOWN` / `RL`——RL 控制器没有 `FIXEDSTAND`；
  `guide` 控制器仍保留它自己的 FSM（`FIXEDSTAND` / `TROTTING` 等），两者相互独立。
- **StandUp Action**：`/rl_quadruped_controller/stand_up`（`control_input_msgs/action/StandUp`）
  调用 `stand_up` 模型；`RL` 是复合状态，内部 `stand_up → locomotion` 两个 phase；
  站立稳定后自动切主运动模型（当前 **himloco**，换 `policy_models.rl.folder` 即换模型）。
- **摔倒自动恢复**：`RL locomotion` 检测到摔倒 → `PASSIVE` 阻尼 0.6 s → `RL stand_up` → 自动
  `RL locomotion`。
- **rqt Action 版页面** + **随机摔倒站立演示**（见下）。

常用入口：[状态机与 Excalidraw 图](docs/state_machine/README.md) ·
[当前验证记录](docs/validation/v0.0.6/README.md) · [智能体接手说明](AGENTS.md) ·
[未解决问题 / 已知限制](todo.md) · [测试](tests/README.md)

## 演示：随机摔倒 → StandUp Action 站起

[![Go2 随机摔倒后由 StandUp Action 站起（GIF 预览）](docs/validation/v0.0.6/go2_random_fall_standup_preview.gif)](docs/validation/v0.0.6/go2_random_fall_standup_demo.mp4)

▶ [完整视频 MP4（15 s · 960×784 · 1.9 MB）](docs/validation/v0.0.6/go2_random_fall_standup_demo.mp4)
· [分镜 contact sheet](docs/validation/v0.0.6/go2_random_fall_standup_contact_sheet.jpg)
· [实测指标 JSON](docs/validation/v0.0.6/random_fall_standup_metrics.json)
· [完整验证记录](docs/validation/v0.0.6/README.md)

- 随机生成 3 个摔倒姿态：`roll/pitch/yaw` 为 −73°/−9°/+124°、−158°/+23°/+86°、
  +106°/+26°/−43°，基座位置/高度与 12 个关节角也随机（`seed 20261227 + 101·i`；
  `scripts/tools/gen_fallen_pose_scene.py`）。
- 每段在控制器处于 `RL locomotion` 时把 MuJoCo 场景换成随机摔倒姿态，并调用同一个
  **StandUp Action**：`RL locomotion → PASSIVE 阻尼 0.6 s → RL stand_up → 自动 RL locomotion`。
  `fsm_state` 始终是 `rl`，**RL 控制器没有 FIXEDSTAND**。
- 结果：**3/3 成功**；每次 Action **2.41 s**；交接 `gz −0.99 ~ −1.00`、
  `mean|q−q0| 0.082–0.103 rad`；成功后保持 2.2 s 无 `Fall detected`；**默认门限未放宽**
  （`gz ≤ −0.90`、`mean|q−q0| ≤ 0.35 rad` 持续 0.30 s + stand_up phase 最短 1.8 s）。
- 另 8 个 near-down/default-tilt 随机样本（keyframe，同一默认门限）也全部恢复成功，合计
  **11/11**。窗口/门限/限制见 [验证记录 §6](docs/validation/v0.0.6/README.md)。
- 复现（WSLg + xdotool；需要已构建好的工作区）：

  ```bash
  bash scripts/run_random_pose_demo.sh
  ```

> 这是 **MuJoCo 仿真样例**：通过 keyframe 注入摔倒姿态，不是随机外力/真实推倒。
> 任意极端姿态、真实碰撞动力学、楼梯/高台和真机仍未验证。

## 1. 能力与当前边界

| 能力 | 状态 |
|---|---|
| WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0（WSLg） | ✅ 已验证 |
| `hardware_unitree_sdk2` + `ros2_control`（`controller_manager` 500 Hz tick） | ✅ 已验证 |
| RL 3 状态 FSM、StandUp Action、`RL` 内部 `stand_up → locomotion` | ✅ 已验证（Action/Probe/rqt/随机摔倒演示） |
| 3 个随机摔倒场景的 keyframe 站立演示 | ✅ 3/3 公开视频；8 个补充样本也成功（11/11） |
| 自动摔倒恢复（IMU 重力阈值 + 阻尼 + stand_up） | ✅ 强制阈值环测试；真实物理摔倒未验收 |
| 物理摔倒（非 keyframe）、任意极端姿态、楼梯/高台、真机 | ⚠️ 未验收（见 [todo.md](todo.md)） |
| `unitree_guide_controller` FSM（独立控制器，含 FIXEDSTAND/TROTTING） | ✅ 保留；键盘/PTP 与实机回归见 [tests/README.md](tests/README.md) |
| OCS2 控制器 | ⚠️ 可选模块，本机依赖未装/未验收 |
| AS2-W 16-DOF 轮足 | ⚠️ 仅导入官方 URDF/STL，集成待办（todo.md） |
| 多技能 FSM（爬楼/高台/盲走等） | ⚠️ 未接入；当前只有 `rl` / `stand` 槽位绑定 |
| TROTTING 大步/长时输入、长时间耐久 | ⚠️ guide 已知限制，见 todo.md |
| 真实 Go2 / 其他机型 | ⚠️ 未验证 |

## 2. 环境与架构

### 2.1 当前环境

| 项 | 版本 / 说明 |
|---|---|
| 系统 | Windows 11 + WSL2，Ubuntu 22.04.5 LTS（WSLg，OpenGL 4.1） |
| ROS2 | Humble（`/opt/ros/humble`，推荐 `ros-humble-desktop`） |
| ros2_control | `controller_manager` 2.54.4；默认 SingleThreadedExecutor（`control_executor:=multi` 可回退） |
| 默认关节/腿顺序 | **FL, FR, RL, RR**；Unitree SDK 线序 FR, FL, RR, RL 由 `HardwareUnitree` 按名称映射 |
| MuJoCo | 4.2.0（Conan 包；`unitree_mujoco` 使用其 C++ SDK） |
| unitree_sdk2 | `be1afa825809fab7b0f1ebd42db6c25a6e080cdb`（Conan；含 bundled CycloneDDS） |
| Conan | 2.36.0（venv `~/.local/venvs/conan`，cache `~/.conan2`） |
| 推理后端 | 默认 **ONNX Runtime 1.18.1**；也可构建/使用 libtorch 2.5.0、MNN 3.0.0 |
| ROS2 RMW | `rmw_fastrtps_cpp`（`scripts/env.sh` 默认） |
| Unitree DDS | CycloneDDS，`interface=lo`、`domain_id=1`（外部 `unitree_mujoco`） |
| 显示 | WSLg（`DISPLAY=:0`）；MuJoCo GUI 需要窗口 |

> 不要在同一工作区混用 ROS2 Jazzy；本仓库是 Humble 回移。

### 2.2 数据流与两套 DDS

```text
unitree_mujoco（Go2Bridge）
   │ CycloneDDS：lo / domain_id=1
   │ rt/lowstate ↑   rt/lowcmd ↓   rt/sportmodestate ↑
   ▼
ros2_control_node / controller_manager（FastDDS）
   ├─ hardware_unitree_sdk2 : HardwareUnitree
   ├─ rl_quadruped_controller : 3 状态 FSM + StandUp Action + fall recovery
   ├─ unitree_guide_controller : 独立 FSM（保留）
   ├─ joint_state_broadcaster → /joint_states
   ├─ imu_sensor_broadcaster → /imu_sensor_broadcaster/imu
   └─ robot_state_publisher → /robot_description, /tf
外部输入：rqt 页 / Action Client / keyboard_input → /control_input（control_input_msgs/Inputs）
```

- **Unitree 侧**用 CycloneDDS（lo, domain 1）；**ROS2 侧**用 FastDDS
  （`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`，不要改成 cyclonedds）。
- **ROS domain**：手动 launch / rqt 默认 `0`；`run_tests.sh` 为 `43`
  （`QUADRUPED_TEST_ROS_DOMAIN_ID` 可覆盖）；`verify_mujoco_sim.sh` 为 `42`；
  `run_rl_pipeline_probe.sh` 为 `43`；随机摔倒演示为 `55`。
- 外部 `unitree_mujoco` 在 `~/quadruped_deps/unitree_mujoco`；
  `scripts/setup_env.sh` 负责依赖、补丁与 Conan 构建。`scripts/build.sh` 用
  `build/conan/conan_toolchain.cmake` 构建 10 个 ROS2 包。

### 2.3 策略槽位 / 模型资产

```yaml
rl_quadruped_controller:
  ros__parameters:
    policy_models:
      rl:    {folder: himloco}    # 主运动模型：stand_up 稳定后自动切它
      stand: {folder: stand_up}   # 模型站立（getup，仅 RL stand_up phase）
      # down 未配置 -> FIXEDDOWN 使用 PD 轨迹
```

- 资产位于 `descriptions/unitree/go2_description/config/{onnx,pytorch,mnn}/<folder>/`；
  默认 `inference_backend: onnx`，**启动时一次性加载**，运行时不切换后端/模型。
- `stand_up` 关键参数：`auto_stand_to_rl: true`、`stand_complete_gravity_z: -0.90`、
  `stand_complete_joint_error: 0.35`、`stand_complete_hold_seconds: 0.30`；
  plus `PolicyState` 的 stand_up phase 最短 **1.8 s**（不是 FSM dwell）。
- `rl` 与 `stand` 槽是必需项；`rl_quadruped_controller` 的 FIXEDDOWN 在没有 `down` 槽时由 PD 轨迹处理。详见 [controllers/rl_quadruped_controller/README.md](controllers/rl_quadruped_controller/README.md)。

## 3. Quick Start（WSL2 + ROS2 Humble）

```bash
cd ~/quadruped_ros2_control
# 首次：apt 依赖、固定 unitree_mujoco/unitree_sdk2、Conan、unitree_mujoco 构建
bash scripts/setup_env.sh
# 构建 10 个 ROS2 包（含 rqt_rl_fsm_control）
bash scripts/build.sh
source scripts/env.sh
```

启动 RL 控制栈（自动启动外部 MuJoCo；`use_rviz:=false` 可无头）：

```bash
ros2 launch rl_quadruped_controller mujoco.launch.py \
  pkg_description:=go2_description use_rviz:=false
```

无手柄操作（另开终端，与 controller 同 `ROS_DOMAIN_ID`，默认 0）：

```bash
bash scripts/run_rqt_control.sh
# 或直接调 Action：
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

- rqt 绿色 **调用站立 StandUp Action**；没有“进入 RL”按钮/一键 command 宏。
  PASSIVE 会走安全路线（先 FIXEDDOWN、1.8 s dwell，再 stand_up）；FIXEDDOWN 等 dwell；
  RL locomotion 先 PASSIVE 阻尼 0.6 s；RL stand_up 会拒绝/abort；cancel 回 PASSIVE。
- 需 `policy_models.stand`（默认 `stand_up`），否则 Action server 不启动；`policy_models.rl`
  也必须存在。rqt 速度按钮仅在 `RL · locomotion` 且无 Action pending 时启用（ly/lx/rx 锁存）。
- 已有仿真器时加 `start_sim:=false`；`start_sim:=true`（默认）会先起仿真器、约 3 s 后起控制栈。

**Guide 控制器（独立 FSM，保留）**：

```bash
ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description
bash scripts/run_keyboard.sh   # 另一终端；键盘输入仅 guide 用
```

Guide 键盘：`2` → 等 2–3 s → `2`（PASSIVE→FIXEDDOWN→FIXEDSTAND）→ `4`（TROTTING）→ 连按
`W` 加速；空格清零；`2` 回 FIXEDSTAND；`1` 回 PASSIVE。详见 §7 与
[commands/keyboard_input](commands/keyboard_input/README.md)。**RL 不用键盘流程**：RL 只能由
StandUp Action 或摔倒恢复进入。

**随机摔倒演示**（需要 WSLg + `xdotool`）：

```bash
bash scripts/run_random_pose_demo.sh
```

**单独调试仿真器**：

```bash
bash scripts/run_mujoco.sh          # 仅 unitree_mujoco；控制栈用 start_sim:=false 接上
```

## 4. RL 控制器状态机

完整表格、Action 路由、时序与图：[docs/state_machine/README.md](docs/state_machine/README.md)。
三张 Excalidraw 风格图：[总览](docs/state_machine/diagrams/go2_rl_fsm_overview.png) ·
[Action 入口流程](docs/state_machine/diagrams/go2_rl_standup_entry.png) ·
[rqt/Action 时序](docs/state_machine/diagrams/go2_rl_standup_action.png)。

- FSM **只有 3 个状态**：`PASSIVE` / `FIXEDDOWN` / `RL`；**没有 `FIXEDSTAND`**。
  `StateRL` 内部 phase：`stand_up`（slot `stand`）→ 稳定后自动 `locomotion`（slot `rl`）。
  `fsm_state` 只有 `passive` / `fixed down` / `rl`；`rl_phase` 为 `stand_up` / `locomotion`
  （非 RL 为空）。
- 命令：`command 1` → PASSIVE；`command 2` → FIXEDDOWN；`command 3` 不再使用；
  `FIXEDDOWN` dwell 1.8 s 后仅 `command 1 → PASSIVE`（`command 2` 不站立）。
- 进入 RL 唯一方式：**StandUp Action**（成功后自动 locomotion）或 **自动摔倒恢复**。
- StandUp Action：`control_input_msgs/action/StandUp`；空 Goal；feedback `phase`
  （waiting_down/damping/stand_up）、`fsm_state`、`elapsed_sec`、`projected_gravity_z`、
  `joint_error`；result `success`+`message`；支持 cancel；约 10 Hz。
  路径：FIXEDDOWN→等 dwell；PASSIVE(无 pending)→先 FIXEDDOWN；PASSIVE(pending)→接续阻尼；
  RL locomotion→PASSIVE 阻尼 0.6 s；RL stand_up→reject/abort；cancel→PASSIVE；
  command 1/2 可 abort/覆盖。
- 自动摔倒恢复：仅 `RL locomotion`；`projected_gz > −0.5` 连续 0.4 s → `PASSIVE` 阻尼 0.6 s
  → `RL stand_up` → 自动 `RL locomotion`（无 Action goal）。
- 稳定交接：`gz ≤ −0.90` 且 `mean|q−q0| ≤ 0.35 rad` 持续 0.30 s，并且 stand_up phase
  已运行 ≥ 1.8 s；满足后切 `locomotion`（Action 才返回 success）。
- 已知限制：Action 无 timeout/重试；任意摔倒/楼梯/真机未验收；`stand` 槽必需；rqt 速度锁存
  无 deadman 等。完整清单见 [todo.md](todo.md) 与 [状态机 §9](docs/state_machine/README.md)。

## 5. 构建、测试与验证

```bash
source scripts/env.sh

# 构建
bash scripts/build.sh

# 快速静态/契约（约 2 s，17 项）
bash scripts/run_tests.sh -m "not integration"

# 完整 pytest（29 项：17 静态 + 12 MuJoCo 集成；需要 WSLg；约 4–5 分钟）
bash scripts/run_tests.sh

# C++ gtest
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
colcon test-result --verbose

# RL 端到端 probe（domain 43；build/rl_pipeline_probe/）
bash scripts/run_rl_pipeline_probe.sh

# 随机摔倒 → StandUp Action 演示（domain 55；WSLg + xdotool）
bash scripts/run_random_pose_demo.sh

# 其它
bash scripts/verify_mujoco_sim.sh          # 20 项 guide smoke 验收（domain 42）
bash scripts/conan_verify.sh               # Conan 最小消费者 / 运行验证
bash scripts/run_executor_cpu_benchmark.sh --runs 3   # single/multi executor CPU 对比
```

**当前版本验证摘要**（详细记录：[docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)）：

- Build 10 packages；**colcon 44 tests / 0 failures**；gtest **37 cases**
  （model_manager 7、observation 6、policy_state 4、rl_inference 20）；静态 **17 passed**。
- 默认 probe（ONNX，`rl=himloco, stand=stand_up`）：`passive → fixed down → StandUp Action
  → RL stand_up → RL locomotion`；500 Hz updates / 50 Hz inference / 300 次推理；
  stand_up→locomotion 实测 1.80 s。
- Action 实测：from FIXEDDOWN（1.8 s）、from PASSIVE（安全路线约 3.7 s）、from RL locomotion
  （先阻尼 0.6 s）、cancel（回 PASSIVE）均通过；强制阈值 −1.5 的摔倒恢复循环通过；
  rqt 点击 Action 成功。
- 随机摔倒演示：3/3 公开姿态成功（2.41 s each；gz −0.99~−1.00；err 0.082–0.103 rad；
  2.2 s 无复倒）；8 个补充 keyframe 样本也成功（11/11）；默认门限未放宽。
- **全量 29 项 pytest（guide 集成）在本轮 v0.0.6 未重跑**；改 guide/common 代码时需要跑。
- 完整 pytest/verify 的结果与输入包络见 `todo.md` / `tests/README.md`；guide 大步/长时
  TROTTING 已知不稳定。

## 6. 目录与脚本

```text
controllers/rl_quadruped_controller/  当前重点：3 状态 FSM + StandUp Action + fall recovery
controllers/unitree_guide_controller/ guide FSM 控制器（保留、独立）
controllers/ocs2_quadruped_controller/ OCS2 可选模块（依赖未装/未验收）
hardwares/hardware_unitree_sdk2/      ros2_control <-> unitree_sdk2
libraries/controller_common/          FSM 基类/StatePassive/StateFixedDown 等
libraries/quadruped_bringup/          共享单命令 MuJoCo + controller launch
libraries/rl_inference/               Torch/ONNX/MNN 纯虚推理后端
commands/control_input_msgs/          Inputs.msg + action/StandUp.action
commands/rqt_rl_fsm_control/          rqt Action 页面（StandUp/阻尼/趴下/速度）
commands/keyboard_input/              guide 键盘节点（/control_input）
descriptions/unitree/go2_description/ Go2 xacro/mesh/控制参数/模型/RViz 配置
descriptions/unitree/as2w_description/ AS2-W 官方 URDF+STL（集成待办）
scripts/                              安装、构建、启动、测试、probe、随机演示、工具
scripts/tools/gen_fallen_pose_scene.py  随机摔倒姿态生成（keyframe 0；seed 20261227）
scripts/tools/random_pose_standup_demo.py 单姿态 random → Load key → StandUp Action runner
scripts/run_random_pose_demo.sh       一键生成 3 个姿态并逐个跑演示
scripts/run_rl_pipeline_probe.sh      端到端 RL probe
scripts/run_rqt_control.sh            rqt 页面
docs/state_machine/                   当前状态机文档 + Excalidraw/PNG + builder
docs/validation/v0.0.6/               当前验证记录 + 随机摔倒 MP4/GIF/contact sheet/metrics
docs/validation/README.md             当前验证索引
tests/                                pytest（17 静态 + 12 MuJoCo 集成）、gtest
conan/                                Conan 2 recipes / consumer / lock / evidence / README
todo.md, version.txt                  当前未解决问题 / 版本说明
```

常用脚本：`scripts/setup_env.sh`（首次环境）、`scripts/build.sh`、`scripts/env.sh`
（必须 source）、`scripts/run_tests.sh`、`scripts/verify_mujoco_sim.sh`、
`scripts/conan_verify.sh`、`scripts/run_mujoco.sh`、`scripts/run_control.sh`、
`scripts/run_keyboard.sh`、`scripts/run_rqt_control.sh`、`scripts/run_rl_pipeline_probe.sh`、
`scripts/run_random_pose_demo.sh`、`scripts/run_executor_cpu_benchmark.sh`、`scripts/cpu_monitor.py`。

`source scripts/env.sh` 会设置 ROS2 Humble + workspace + FastDDS，并 source
`build/conan/conanrun.sh`，同时移除 `LD_LIBRARY_PATH` 中的 `/opt` 路径。

## 7. 常见问题（Troubleshooting）

**`ros2: command not found` / `ROS_DISTRO` 为空**
`source scripts/env.sh`（或 source `/opt/ros/humble/setup.bash` + `install/setup.bash`）。

**首次安装 / `find_package(mujoco)` 失败**
先 `bash scripts/setup_env.sh`，确认 `build/conan/conan_toolchain.cmake` 存在，再
`bash scripts/build.sh`；不要手动把 CMake 指到 `/opt` 或 `/usr/local`。修改 recipe 后
`CONAN_RELOCK=1 bash scripts/conan_install.sh` 再 `bash scripts/build.sh`。

**build cache / `/opt` 库**
`rm -rf build install log` 后重跑 `setup_env.sh && build.sh`；`env.sh` 会优先 Conan；
`ldd install/hardware_unitree_sdk2/lib/libhardware_unitree_sdk2.so | grep -E 'ddsc|mujoco'`
应指向 `~/.conan2/...`。

**`unitree_mujoco` 编译报 4.2.0 错误**
确认 `scripts/setup_env.sh` 已应用 `scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`；
不要在 4.2.0 上套 3.3.3 patch。

**已有仿真器 / controller manager 找不到 / spawner “already loaded”**
`unitree_mujoco` 使用固定的 Unitree domain 1 + `lo`，同一时间只能有一个实例。清理残留：
`pgrep -af 'unitree_mujoco|ros2_control_node|ros2 launch|rqt_gui'`，确认为本次测试进程后
结束；或 `pkill -x unitree_mujoco`、`kill -INT <ros2 launch pid>`。`run_tests.sh` 与
`verify_mujoco_sim.sh` 不要并发跑。

**rqt/Action 没反应 / 状态一直 passive / 找不到 Action**
确认 controller 与 rqt/Action client 使用相同 `ROS_DOMAIN_ID`（手动默认 0）；controller
必须在 `on_activate` 且 `policy_models.stand` 存在时才有 StandUp action server；RL 只由
StandUp Action 或自动摔倒恢复进入。`fsm_state` 只有 passive/fixed down/rl；
`rl_phase` 只有 stand_up/locomotion/空。

**RL 从 PASSIVE 调 Action 为什么先趴下？**
启动 PASSIVE 的机器人可能仍然站着；直接对站姿跑 getup 会带倒。当前 PASSIVE（无 fall
pending）的 Action 会先走 FIXEDDOWN（1.8 s dwell）再 stand_up。FIXEDDOWN 直接调 Action
约 1.8 s；RL locomotion 调 Action 先 0.6 s 阻尼。

**`ros2 launch` 卡在 spawner 等待 `/controller_manager`**
本机偶发 FastRTPS 发现慢；清理 `/dev/shm/fastrtps_*`、`/dev/shm/sem.fastrtps_*` 后重启
controller launch；可周期性重发 `/robot_description`（`std_msgs/String`）辅助发现。不要
同时保留多个 controller launch。

**WSLg 截图黑屏 / 窗口看不到**
WSLg 下 `xwd`/`scrot` 对 MuJoCo OpenGL 帧缓冲为黑色，请用 Windows 侧抓窗口
（`msrdc` 的 “MuJoCo : go2 scene (Ubuntu-22.04)”）；`DISPLAY=:0`。随机演示的媒体就是用
Windows 侧抓帧合成。

**`/joint_states` 顺序不是 FL, FR, RL, RR**
controller 内部接口顺序是 FL, FR, RL, RR，但上游 `joint_state_broadcaster` 的
`joint_names_` 来自 `unordered_map`，话题里的 name 数组顺序不保证；请按 name 取值。

**随机摔倒演示启动失败 / 姿态弹飞**
该演示需要 WSLg + `xdotool`；`Load key` 用窗口相对坐标 (75, 540)。随机姿态写在 MuJoCo
keyframe 0 中（因为 hinge 实际角度是 `qpos − ref`，不能用 joint `ref` 设置初始角）；
如果换 seed 后穿地/弹飞，用 `--lift` 抬高基座。脚本用 domain 55，会清理残留 sim/controller，
不要与手动 rqt 栈同时运行。

**Guide 键盘转向死区 / 长时 TROTTING / 速度锁存**
`|rx| ≲ 0.4` 时 guide 可能不转向；长时大输入 TROTTING 已知偶发失稳；键盘速度锁存，空格清零；
详见 [todo.md](todo.md) 与 [tests/README.md](tests/README.md)。

**想切多线程 executor / CPU 对比**
`bash scripts/run_control.sh control_executor:=multi`（或 `CONTROL_EXECUTOR=multi`）；
`bash scripts/run_executor_cpu_benchmark.sh --runs 3` 与
`python3 scripts/cpu_monitor.py --duration 30`。

## 8. 后续工作 · 许可

- 未完成/未验收事项与风险记录统一在 [todo.md](todo.md)（Action timeout/重试、真实物理摔倒、
  任意姿态、rqt 细节、多技能 FSM、AS2-W、guide TROTTING 等）。改动 RL/FSM 后同步更新
  [docs/state_machine/README.md](docs/state_machine/README.md)、图与
  [docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)。
- 上游：[legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)；
  fork：[LsqyRobot/quadruped_ros2_control](https://github.com/LsqyRobot/quadruped_ros2_control)。
  [unitree_mujoco](https://github.com/legubiao/unitree_mujoco)、
  [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)、
  [MuJoCo 4.2.0](https://github.com/google-deepmind/mujoco)、[Conan 2](https://docs.conan.io/2/)。
- 许可：根目录 [LICENSE](LICENSE)（Apache-2.0）；第三方归属见 `LICENSES/`、上游仓库与
  `conan/recipes/*/licenses/`。
