# AGENTS.md — 智能体工程接手说明

> 给第一次接触本仓库的 coding agent：先读本文件，再读状态机设计文档；不要凭目录名猜行为。
> v0.0.6 的 RL 3 状态 FSM + StandUp Action 已合并到 main 并继续作为 Go2 验证基线；
> **当前迭代分支 `v0.0.11`**（基于已合并的 v0.0.10）。v0.0.10 已合并：walk_natural v13 + 仿真时间选择；v0.0.9 已合并：Webots 接入 + PS5 控制视频；v0.0.7 已合并：移除 Gazebo、Webots
> R2025a 基础适配、关节数配置驱动。**v0.0.8 新增 G1 29-DoF 人形 passive-only 接入**
> （[g1_description](descriptions/unitree/g1_description/README.md)、`HardwareUnitreeG1`、
> `passive_only`、`scripts/run_g1_passive.sh`）。Go2 主运动模型由 `himloco` 切到用户自训的
> `walk_natural`（`rl` 槽，225 维/5 帧 term-major 观测，per-leg FL,FR,RL,RR 关节顺序，
> `action_scale=0.25`，kp=25/kd=0.5；见
> [walk_natural README](descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)）。
> **v0.0.9 重点修复 Webots 接入**：`Go2.proto` 的 Physics 移到顶层 Robot（旧版在 trunk 子 Solid，
> base 被钉死、只动腿），加 GPS odometer、smoke 扩展为 StandUp + vx 行走/停止，PS5 `--webots`
> 与 `run_webots.sh` 已接入；见 [docs/webots.md](docs/webots.md)。
> **v0.0.10 时间源（`use_sim_time`）**：MuJoCo 默认 `false`（墙钟）；Webots 默认 `true`
> （`Ros2Supervisor` 发 `/clock`，driver/controller_manager/控制器用仿真时间）。`PolicyState`
> 的 50 Hz 采样改由 controller 时间戳驱动（只有 inference worker 线程），StandUp / FSM 计时也
> 随 controller 时间；PS5 node、smoke/probe 的等待窗口仍墙钟。见 §4 与
> [docs/webots.md](docs/webots.md) 的“时间源”小节。
> 其余限制见 [todo.md](todo.md) §4/§8/§9/§10/§11/§12。
> 仓库：`LsqyRobot/quadruped_ros2_control`（fork 自 `legubiao/quadruped_ros2_control`）。
> 本机 WSL 路径：`/home/lsqy_robot/quadruped_ros2_control`；默认分支 **`main`**。
> 行为以代码 + [docs/state_machine/README.md](docs/state_machine/README.md) 为准。
> **Windows/WSL 工作区提醒**：如果 Windows 端 coding agent 的会话连着
> `\\wsl.localhost\Ubuntu-22.04\home\lsqy_robot\quadruped_ros2_control`，导致所有命令（连
> `wsl.exe` 也）在启动前就报 `The network name cannot be found`，**不要重启 WSL**；按 §10 切到
> C 盘本地 clone `C:\Users\76730\Desktop\quadruped_ros2_control` 工作。WSL 原仓库仍是
> ROS/Webots 构建与测试环境。
> **自主仿真**：用户通常只提诉求；Windows agent 应自己按 §11 跑 static / gtest / MuJoCo probe /
> Webots smoke，给证据和未验证项，不要把“请你本地运行一下”推回给用户。

## 0. 先读这些（按顺序）

| 顺序 | 文件 | 用途 |
|---|---|---|
| 1 | [docs/state_machine/README.md](docs/state_machine/README.md) | **当前状态机唯一权威说明**：3 状态、RL 内部 phase、StandUp Action、command 表、门限、时序、已知问题、3 张 Excalidraw 图 |
| 2 | [docs/validation/v0.0.10/README.md](docs/validation/v0.0.10/README.md) · [v0.0.9](docs/validation/v0.0.9/README.md) · [v0.0.6](docs/validation/v0.0.6/README.md) | 当前 v0.0.10：Webots + PS5 控制视频/实测（v13）；v0.0.9 / v0.0.6：历史记录 |
| 3 | [todo.md](todo.md) | 当前未解决 / 未验收问题（先看第 1–3 节） |
| 4 | [README.md](README.md) · [docs/README.md](docs/README.md) | 根 README 是导航+演示+最短路径；docs/README 是分类文档总索引；细节在 quickstart / architecture / build_test / troubleshooting 等 |
| 5 | [hardwares/README.md](hardwares/README.md) · [docs/webots.md](docs/webots.md) | **改硬件/接口/通信前必读**：controller_manager 加载 hardware、接口合同、非话题通信、MuJoCo↔真机兼容；Webots R2025a 适配见 docs/webots 与 [webots_quadruped_hardware/README.md](hardwares/webots_quadruped_hardware/README.md) |
| 6 | [controllers/rl_quadruped_controller/README.md](controllers/rl_quadruped_controller/README.md) | RL 包实现：模型清单、槽位、观测/推理、FSM、rqt；总览见 [controllers/README.md](controllers/README.md) |
| 7 | [tests/README.md](tests/README.md) | pytest / gtest 结构与断言 |
| 8 | [docs/validation/README.md](docs/validation/README.md) | 当前验证记录索引（只列当前版本） |

> 工作树只保留**当前版本**的文档/验证/媒体。旧版本内容需要时在 git 历史中查找；不要照抄
> 旧设计（如 FIXEDSTAND、command 3→RL、旧 rqt 一键宏）来实现当前功能。

## 1. 工程一句话

Go2 四足机器人（12 关节）在 **WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0 +
ros2_control** 下的控制栈：`unitree_guide_controller` 是独立保留的 guide FSM（含
FIXEDSTAND/TROTTING 等）；`rl_quadruped_controller` 是当前重点（3 状态 FSM + Action）；
`ocs2_quadruped_controller` 是保留但**依赖未装、未验收**的可选模块。不要删 guide/OCS2。

当前 RL 控制链（默认 ONNX；`policy_models`: `rl=walk_natural`、`stand=stand_up`、`down` 未配置）：

```text
PASSIVE（阻尼 kp=0/kd=1） --command 2--> FIXEDDOWN（PD 轨迹，1.8 s dwell）
                                                │
              StandUp Action / 自动摔倒恢复 ───┴─→ RL stand_up（slot stand = stand_up ONNX）
                                                        │ 最短 1.8 s + gate 0.30 s
                                                        ▼
                                                RL locomotion（slot rl = 主运动模型；当前 walk_natural）
```

## 2. 当前状态机（v0.0.6，不要改回旧设计）

RL 控制器 FSM **只有 `PASSIVE` / `FIXEDDOWN` / `RL`**，没有 `FIXEDSTAND`、没有
`StateFixedStand.{h,cpp}`、没有 `PolicyTransition::STAND`；`FSMStateName::FIXEDSTAND` 只属于
独立 guide 控制器。`command 3` 不使用。

| 状态 | 默认行为 | 命令/自动转移 |
|---|---|---|
| `PASSIVE` | `StatePassive`：kp=0、kd=1，command=0 | 仅 `command 2 → FIXEDDOWN`；`0/1/3` 保持；无 dwell |
| `FIXEDDOWN` | PD 轨迹（无 `down` 槽；tanh 1.2 s → down_pos，1.8 s dwell 后才接受切换）；进入清 command=0 | dwell 后仅 `command 1 → PASSIVE`；`0/2/3` 保持；**`command 2` 不站立** |
| `RL`（复合 `StateRL`） | phase `stand_up`（`stand` 槽）→ 稳定后 phase `locomotion`（`rl` 槽 = 主运动模型，当前 walk_natural；换 `policy_models.rl.folder` 可换模型，FSM 不变） | `command 1 → PASSIVE`；`command 2 → FIXEDDOWN`；`0/3` 保持 RL；无 dwell |

- **StandUp Action**：`control_input_msgs/action/StandUp`；`/rl_quadruped_controller/stand_up`；
  空 Goal；feedback（phase waiting_down/damping/stand_up、fsm_state、elapsed、gz、joint_error）；
  result success/message；支持 cancel；约 10 Hz。
  - FIXEDDOWN → 等 dwell → RL stand_up；PASSIVE(无 pending) → 先 FIXEDDOWN（安全趴下）→ dwell
    → RL stand_up；PASSIVE(pending) → 接续阻尼到 0.6 s；RL locomotion → 先 PASSIVE 阻尼 0.6 s；
    RL stand_up → reject/abort；cancel → PASSIVE；command 1/2 可 abort/覆盖。
  - **Action success 仅在 stand_up 稳定并已自动切到 locomotion（主模型）时返回**。
- 自动摔倒恢复：仅 `RL locomotion`；`projected gz > −0.5` 连续 0.4 s（command≠1/2、无 action
  goal）→ PASSIVE 阻尼 0.6 s → RL stand_up → 自动 RL locomotion；不经过 Action、无 FIXEDSTAND。
- 稳定门限：`gz ≤ −0.90` 且 `mean|q−q_default| ≤ 0.35 rad` 连续 0.30 s，并且 stand_up phase
  已运行 ≥ 1.8 s（`PolicyState::min_dwell_ticks_`；不是 FSM dwell）。
- 状态反馈（transient_local，切换 + 5 Hz）：`/rl_quadruped_controller/fsm_state`
  （`passive`/`fixed down`/`rl`）、`/rl_quadruped_controller/rl_phase`
  （`stand_up`/`locomotion`，非 RL 为空）。
- 控制输入：`/control_input`（统一 `control_input_msgs/msg/Inputs`：`std_msgs/Header header`
  （stamp + frame_id `base`）+ `uint8 command` + `geometry_msgs/Twist twist`），值锁存。
  **标准 body frame**：`twist.linear.x=vx` 前进、`linear.y=vy` 左、`linear.z=vz` 上
  （guide debug/OCS2；RL 忽略）、`angular.z=rz` 逆时针/左转；`angular.x/y` 仅 guide FreeStand
  roll/pitch。**没有 lx/ly/rx/ry，也没有轴翻转映射**；RL `commands` 观测=[vx,vy,rz] 直接取值。
  所有发布者填 header.stamp；当前不做 stale timeout；
  进入 PASSIVE/FIXEDDOWN 清 command=0；开始 stand_up 前 controller 清 command 与速度。
- rqt 页：绿色 **StandUp Action** 按钮、阻尼/趴下/停止取消、仅 `RL · locomotion` 时可发速度；
  没有“进入 RL”按钮/旧一键宏。
- 摔倒检测仅 RL locomotion；`FIXEDDOWN` / `RL stand_up` 中不检测；PASSIVE 手动进入不自动站起。

更细的逐 tick 规则、图、边界见 [docs/state_machine/README.md](docs/state_machine/README.md)。
**改 FSM 时同步改代码 + 该文档 + Excalidraw 图 + rqt + probe + 静态/gtest + validation + todo。**

## 3. 与用户协作的约定

- 与用户用**中文**交流（文档也以中文为主）。
- **先 review、后推送/申请合并**：功能改完后先把代码/设计文档交给用户浏览；用户确认后再
  push / 创建 PR，不要自行申请合并。未确认前：本地 commit + 改动摘要 + 测试证据 + 未解决项。
- 分支：`main` 是默认分支（用户口头可能说 master）；前一个分支合并后 fetch 最新 main，再从
  它切下一个 `v0.0.x` 分支。不要直接改 main，不要 force push。对比链接格式：
  `https://github.com/LsqyRobot/quadruped_ros2_control/compare/main...v0.0.x?expand=1`
  （不要发 `/pull/new`）。
- 只聚焦 RL 控制器；guide/OCS2 模块保留；OCS2 当前未验证，不要启动。
- 不要过夸验证：仿真通过 ≠ 真机/任意姿态安全；未验收项记入 [todo.md](todo.md)。
- **文档/验证/媒体只保留当前版本**（当前验证版本 v0.0.10；v0.0.11 是工作流/文档分支）：不要提交旧版本的验证记录、截图、录屏；
  发新版时删除上一版整个验证目录/媒体（git 历史会保留）。验证媒体在
  `docs/validation/v0.0.6/`（FSM/随机摔倒基线）、`docs/validation/v0.0.9/` 与
  `docs/validation/v0.0.10/`（Webots 视频）；
  当前 FSM 图在 `docs/state_machine/diagrams/`；功能资产（`.images/` 机器人图、模型纹理、
  description 文档图）保留。
- 用户会逐项看设计文档与图；图保持 Excalidraw 风格、可编辑（`.excalidraw` + PNG + builder），
  不要只留 PNG 或 mermaid 截图。
- **C++ 代码风格**：用户偏好 Google 风格并以自己的 `~/.clang-format` 为准（Google 基础、
  IndentWidth 4、ColumnLimit 200、按文件推导指针风格等）；用户 Vim 保存时会自动格式化。
  新写/改动的 C++ 文件提交前先跑 `clang-format --style=file -i <files>`，不要写回旧版风格，
  否则用户保存时会产生格式 diff。纯格式改动单独提交并说明。Python/README 沿用现有约定。

## 4. 构建 / 运行 / 测试

```bash
cd /home/lsqy_robot/quadruped_ros2_control
source scripts/env.sh          # ROS2 Humble + workspace + FastDDS + Conan runtime（必须）

bash scripts/build.sh          # 12 个包（含 rqt、webots_quadruped_hardware、g1_description）
bash scripts/run_tests.sh -m "not integration"   # 快速静态/契约 20 项（~2 s）
bash scripts/run_tests.sh                       # 完整 pytest 32 项；需要 WSLg；会自启停 sim/ctrl
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
colcon test-result --verbose                    # 当前 45 tests / 38 gtest cases
bash scripts/run_rl_pipeline_probe.sh           # domain 43；build/rl_pipeline_probe/
bash scripts/run_random_pose_demo.sh            # 随机摔倒演示；domain 55；WSLg+xdotool

# Webots R2025a（可选；本机 Linux Webots，先见 docs/webots.md 的前置条件）
bash scripts/run_webots.sh                     # Webots RL 栈：默认 GUI + 仿真时间；--headless / --odometer-log
bash scripts/run_webots.sh use_sim_time:=false # 同一栈回退墙钟（不启 Ros2Supervisor）
bash scripts/run_webots_smoke.sh                # headless smoke：StandUp + vx 前进/停止（非 CI；默认 sim time）
WEBOTS_USE_SIM_TIME=false bash scripts/run_webots_smoke.sh  # smoke 墙钟回退
bash scripts/run_ps5_joystick.sh --webots      # PS5 + Webots 一键（默认 GUI + sim time；--webots-headless 无窗口）

# G1 29-DoF 人形 passive-only（v0.0.8；自动选 default-route 网卡，本机 eth4）
bash scripts/run_g1_passive.sh                  # 3 controllers active + fsm_state=passive；会倒地
```

手动运行：

```bash
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
# 另开终端（同 ROS_DOMAIN_ID，默认 0）：
bash scripts/run_rqt_control.sh
ros2 action send_goal /rl_quadruped_controller/stand_up control_input_msgs/action/StandUp "{}" --feedback
```

- 环境：WSL2 Ubuntu 22.04、ROS2 Humble、MuJoCo 4.2.0、Conan 2.36.0、libtorch 2.5.0 /
  ONNX Runtime 1.18.1 / MNN 3.0.0；外部 `unitree_mujoco` 在 `~/quadruped_deps/...`。
- **ROS domain**：手动/rqt 默认 0；`run_tests.sh` 43；`verify_mujoco_sim.sh` 42；RL probe 43；
  随机摔倒演示 55；unitree DDS 固定 domain 1。rqt/Action 必须与 controller 同 domain。
- **时间源（v0.0.10）**：launch 参数 `use_sim_time`；**MuJoCo 默认 false（墙钟，没有 `/clock`）**，
  **Webots 默认 true（仿真时间）**。Webots 默认会向运行时 world 追加 `Ros2Supervisor`、启动
  `webots_ros2_driver/ros2_supervisor.py`（`/Ros2Supervisor/clock`→`/clock`），driver 和
  controller_manager 的 `use_sim_time` 都为 true。`PolicyState` 50 Hz 采样由 500 Hz controller
  时间戳驱动（没有 sampler 线程；只剩 inference worker），`RlQuadrupedController` 的 StandUp
  elapsed/feedback 用 `rclcpp::Time`；FIXEDDOWN dwell、stand gate、fall recovery 本就用 tick 数，
  跟随仿真时间。墙钟回退：`run_webots.sh use_sim_time:=false` 或
  `WEBOTS_USE_SIM_TIME=false bash scripts/run_webots_smoke.sh`（PS5 wrapper 同样认该 env）。
  PS5 node 的 UDP 超时、smoke/probe 的等待和按键窗口仍为墙钟；`use_sim_time=true` 的 MuJoCo
  需要外部 `/clock`（本仓库不提供）。Isaac Sim 接入约定默认 `use_sim_time:=true`（当前未接入）。
- `scripts/build.sh` 用 `--symlink-install`，12 包包含 `rqt_rl_fsm_control`、
  `webots_quadruped_hardware` 与 `g1_description`，不要漏（Webots ROS 包由 `setup_env.sh` apt
  安装；Webots 本体需单独安装 R2025a）。
- 修改 FSM 的最低验证：build + 静态 20 + colcon 45 + probe + Action from FIXEDDOWN/PASSIVE/
  RL locomotion + cancel + 强制摔倒阈值循环；涉及 rqt 时实机点一次并保存当前版本截图；
  涉及随机演示时跑 `run_random_pose_demo.sh`。
- 全量 pytest 32 项（20 静态 + 12 MuJoCo 集成）v0.0.8 本轮已全部分项通过：静态 20；guide
  `tests/test_mujoco_e2e.py` 11/11；keyboard 1/1。改 guide/common 时仍必须重跑全量。
- 当前基线：12 packages（v0.0.6 验证时 10，v0.0.7 新增 Webots package，v0.0.8 新增
  `g1_description`）/ 45 colcon tests / 38 gtest cases（model_manager 8、observation 6、
  policy_state 4、rl_inference 20）/ 静态 20 / pytest 32 items。v0.0.9 的 Webots 有
  `scripts/run_webots.sh`、`run_webots_smoke.sh`（StandUp + vx 前进/停止，手工运行，非
  pytest/CI 门禁）；静态 20 已含 Webots（physics/odometer）/G1/统一控制输入/PS5 契约。

### WSL / 本机小贴士

- **Windows agent 首选 C 盘本地 clone（§10）**：若会话连接 `\\wsl.localhost\...` 导致任何命令
  启动即报 `The network name cannot be found`，在会话层面断开 UNC 并只连接
  `C:\Users\76730\Desktop\quadruped_ros2_control`；改 cwd 到 `$env:TEMP` 不能绕过。WSL 原生
  仓库仍用于 ROS/Webots 构建与测试；两边通过分支同步。完整步骤/命令见 §10。
- 从 Windows 调 WSL：`wsl.exe -d Ubuntu-22.04 -- bash -lc "..."`；复杂引号/中文写 `/tmp/*.sh|py`
  再执行。PowerShell 不要依赖 POSIX 管道。
- WSLg 下 MuJoCo OpenGL 的 x11grab/xwd 是黑屏；验证截图/视频用 **Windows 侧**抓 `msrdc` 的
  “MuJoCo : go2 scene (Ubuntu-22.04)” 窗口（随机摔倒媒体的做法）。rqt 窗口也可能在副屏。
- 偶发 FastRTPS 发现慢（spawner 等 `/controller_manager`）：清理 `pkill -x unitree_mujoco`、
  残留 `ros2_control_node`/launch、`/dev/shm/fastrtps_*`、`/dev/shm/sem.fastrtps_*` 后重启；
  可周期性重发 `/robot_description`（`std_msgs/String`）辅助发现；不要同时开多个 controller。
- 测试/探针出错会留下 sim/controller：检查
  `pgrep -af 'unitree_mujoco|ros2_control_node|rqt_gui'`，确认后清理。
- 临时改配置做强制测试（如 `fall_recovery.gravity_z_threshold: -1.5`）后必须恢复并 `git diff`。
- 不提交 `build/`、`install/`、`log/`、`.log`、`.typescript`；原始抓帧/日志不入库；当前版本
  的 MP4/GIF/contact sheet 可入库（GitHub 单图建议 <10 MB；本次 GIF 6.6 MB）。
- **MuJoCo 随机姿态的坑**：hinge 实际角度 = `qpos − ref`，qpos0 = `ref`；把角度写进 joint
  `ref` 并不能设置物理初始角。随机姿态写在 `<keyframe><key name="home" qpos="...">`（key 0），
  由 runner 用 xdotool 点击 MuJoCo `Load key`（窗口相对坐标 (75,540)，client 1706×960）载入；
  换 UI 缩放改 `LOAD_KEY_CLICK`；换 seed 若穿地用 `--lift`。这是演示工具，不是产品接口。
- 演示 runner 使用 `ROS_DOMAIN_ID=55` 并清理残留 sim/controller；别与手动 rqt 栈同时跑。
- **G1 适配的坑（v0.0.8）**：G1 29-DoF 用 `unitree_hg` 的 LowState（2092 B）；在 WSL `lo` 上
  **跨进程收不到** hg LowState（Go2 1180 B / hg LowCmd 1004 B 正常），不能据此判定没发；用
  default-route multicast-capable 接口（本机 `eth4`）同时配置 `unitree_mujoco -n` 与 hardware
  的 `network_interface`。`run_g1_passive.sh` 自动选接口并导出 `G1_DDS_INTERFACE`；Go2 仍用
  `lo`。`passive_only: true` 时 RL 控制器不加载 `policy_models`、忽略 `/control_input` 与
  StandUp，`fsm_state` 恒为 passive；G1 会倒地（预期），没有 G1 站立/行走策略。
- **Go2 walk_natural 的坑（v0.0.8 接入；当前权重 v13，2026-12-29 整体替换，旧权重不保留）**：默认 `rl=walk_natural`；它的训练侧关节顺序是 per-leg
  FL,FR,RL,RR，**不是** `stand_up` 的 joint-type-major（getup 强制 physx 顺序；walk 用 Newton
  默认顺序）。若照抄 stand_up 的 `joint_order`，机器人会立刻塌掉/倒退。换模型先核对训练日志的
  `Resolved joint names for the action term JointPositionAction`；`vx=0.15` 几乎不动是策略在
  小命令下步幅小，用 `vx=0.5` 验收。**当前 v13**：MuJoCo 6 s body_x=2.018 m（~0.336 m/s）；
  **Webots 8 s smoke PASS**（默认 sim time，body_x 1.523 m；墙钟回退 1.598 m）；低命令（v13，切换前
  wall 测得）vx=0.4 0.737 m/6 s、
  vx=0.3 0.125 m/6 s、vx=0.2 后退，未验收；PS5 控制视频见
  [docs/validation/v0.0.10](docs/validation/v0.0.10/README.md)；详见
  [walk_natural README](descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)。
- **Webots 接入（v0.0.9）**：本机 Webots 是 WSL 内 Linux R2025a（`/usr/local/webots/webots`），
  用 `webots-controller --protocol=ipc`（`webots_ros2_driver` 默认 WSL 逻辑假设 Windows TCP，
  不能直接用）；`webots_ros2_control::Ros2Control` 内嵌 controller_manager，配
  `<webots><plugin type="webots_ros2_control::Ros2Control"/></webots>` + `xacro/webots_control.xacro`
  （`WEBOTS=true`）；`WebotsGo2System` 继承 `Ros2ControlSystemInterface`。**最重要的坑**：
  Go2.proto 顶层 Robot 必须有 Physics 且 IMU/GPS/关节直接挂在 Robot 下；旧版 Physics 在 `trunk`
  子 Solid 会让 Webots 把 base 钉在静态环境（PASSIVE 不倒地、odometer z 恒 .35、`vx` 不前进，
  只是腿在动）。设备/电机父 Solid 必须有 Physics，否则 warning/IMU 全 0/torque feedback 失败。
  GPS `odometer` 给世界系 position/velocity；速度用位置差分；力矩按 `wb_motor_get_max_torque`
  钳位；2 ms 步长；v0.0.10 默认 `use_sim_time=true` + Ros2Supervisor `/clock`（`use_sim_time:=false`
  回退墙钟，不启动 supervisor）；不能与 MuJoCo 栈并行；spawner 给
  `--service-call-timeout 60` 等较长超时（WSL2 FastDDS 慢发现）。**旧权重**验证过 RL StandUp、
  `vx` 0.546 m/3 s + 停、PS5 L2+X 起立/趴下；**当前 v13 MuJoCo 6 s 2.018 m、Webots 8 s smoke
  PASS 1.523 m**（低命令 v13：vx=0.2 后退、vx=0.3 仅 0.125 m/6 s，未验收）。GUI 启动、guide 加载通过；
  `run_ps5_joystick.sh --webots` 默认开 GUI，
  `--webots-headless` 无窗口；GUI 还需 Viewpoint 朝向 Go2（旧版背对原点只显示天空）+
  `follow "go2"`，已截图确认可见；`vy`/`rz`、低命令、fall recovery、随机演示、`mode:=fast`
  未测；切到仿真时间后已验证 8 s smoke（500/50/50 Hz sim）与 PS5 L2+X 全流程，但 fall recovery/
  cancel/guide 在 sim time 下未复测。用 `scripts/run_webots.sh` / `run_ps5_joystick.sh --webots` /
  `run_webots_smoke.sh`；
  清理 `pkill -f 'webots_quadruped_hardware webots.launch.py'`、`pkill -f webots_ros2_driver/driver`、
  `pkill -f '/usr/local/webots/bin/webots-bin'`。

## 5. 代码地图

| 位置 | 作用 |
|---|---|
| `controllers/rl_quadruped_controller/` | 当前重点 RL 控制器 |
| `src/RlQuadrupedController.cpp` / `include/.../RlQuadrupedController.h` | 3 状态调度、StandUp Action server、fall recovery、fsm_state/rl_phase 发布 |
| `src/FSM/StateRL.cpp` / `include/.../FSM/StateRL.h` | 复合 RL：stand_up ↔ locomotion |
| `src/FSM/PolicyState.cpp` | 策略 runner、stand_up 1.8 s + gate、500/50 Hz 队列；采样由 controller 时间戳（sim/wall）驱动 |
| `include/.../FSM/PolicyTransition.h` | command→FSM 映射（RL/DOWN；STAND_UP 仅内部 phase） |
| `test/test_policy_state.cpp`, `test_model_manager.cpp`, `test_observation_pipeline.cpp` | gtest |
| `hardwares/README.md` | 硬件层总览：ros2_control 加载链、接口合同、非话题通信、MuJoCo/真机兼容、新增硬件清单 |
| `hardwares/hardware_unitree_sdk2/` | Go2 `SystemInterface` 插件（`HardwareUnitree`）：DDS 通道、read/write、接口映射、xacro plugin |
| `hardwares/webots_quadruped_hardware/` | Webots R2025a Go2 硬件插件（`WebotsGo2System`，Webots C API）+ launch/proto/world；v0.0.9 修 base Physics 钉死 + GPS odometer + StandUp/vx 行走（`docs/webots.md`） |
| `descriptions/unitree/g1_description/` | G1 29-DoF 人形 xacro/URDF+网格、passive-only `robot_control.yaml`（`passive_only: true`）；README 有 eth4 说明与限制 |
| `hardwares/hardware_unitree_sdk2/{include/.../HardwareUnitreeG1.h,src/HardwareUnitreeG1.cpp}` | G1 `HardwareUnitreeG1`：`unitree_hg` 29 关节+IMU、PASSIVE 默认 kd=1、CRC、按名映射 |
| `scripts/run_g1_passive.sh` | G1 passive 一键启动（自动选 default-route 网卡并导出 `G1_DDS_INTERFACE`） |
| `scripts/ps5_bridge_windows.py` · `scripts/run_ps5_bridge_windows.cmd` | Windows 侧 PS5 DualSense HID → UDP 桥（纯 ctypes，无第三方包） |
| `scripts/tools/ps5_control_node.py` · `scripts/run_ps5_control.sh` | WSL 侧 UDP → 统一 `/control_input` + StandUp Action；L2+X 状态相关站立/趴下（订阅 `fsm_state`/`rl_phase`）；`docs/joystick/ps5_joystick_contol.md` |
| `scripts/run_ps5_joystick.sh` | **PS5 一键启动**：自动检测/起 Go2 RL 栈（MuJoCo 或 `--webots`）→ Windows HID bridge（WSL interop）→ WSL node；Ctrl+C 清理；`--no-stack/--no-bridge/--rviz/--webots/--webots-gui/--webots-headless/--port` |
| `commands/README.md` | 输入/状态话题总览；`commands/control_input_msgs/` = `msg/Inputs.msg` + `action/StandUp.action` |
| `docs/README.md` | 分类文档总索引；`docs/{quickstart,architecture,build_test,troubleshooting,webots}.md` 为对应主题详情 |
| `commands/rqt_rl_fsm_control/` | rqt Action 页面（Python 插件：`rqt_rl_fsm_control/fsm_control.py`） |
| `libraries/controller_common/` | FSM 基类、StatePassive、StateFixedDown；guide 默认 `allow_stand_transition=true`，RL 传 false |
| `descriptions/unitree/go2_description/config/robot_control.yaml` | 控制器/槽位/fall_recovery 参数 |
| `descriptions/unitree/go2_description/config/{onnx,pytorch,mnn}/<model>/` | 模型 + config.yaml（stand_up 在 onnx/pytorch stand_up；无 mnn stand_up） |
| `libraries/rl_inference/` | Torch/ONNX/MNN 纯虚 InferenceBackend |
| `libraries/quadruped_bringup/launch/mujoco.launch.py` | 共享单命令 launch（sim + rsp + controller_manager + broadcasters + controller） |
| `scripts/tools/rl_pipeline_probe.py` | 当前 probe：PASSIVE→cmd2→FIXEDDOWN→StandUp→stand_up→locomotion→6 s 前进；断言无 fixed stand |
| `scripts/tools/gen_fallen_pose_scene.py` | 随机摔倒姿态生成（keyframe 0；seed 20261227+101·i；--lift） |
| `scripts/tools/random_pose_standup_demo.py` | 单姿态 runner：normal→RL loco→换随机 scene→Load key→StandUp Action→hold/检查复倒 |
| `scripts/run_random_pose_demo.sh` | 一键生成 3 个场景并逐个跑演示 |
| `scripts/run_webots_smoke.sh` | Webots R2025a headless smoke：启动 → StandUp → `vx=0.5` 8 s 位移检查；默认 sim time（旧权重 3 s PASS 0.546 m；当前 v13 8 s PASS 1.523 m；`WEBOTS_USE_SIM_TIME=false` 墙钟回退 1.598 m） |
| `scripts/run_webots.sh` · `scripts/tools/webots_control_probe.py` | Webots 一键启动（默认 GUI/`--headless`）；smoke 的 `/control_input`+IMU yaw+odometer 行走探针 |
| `docs/state_machine/` | 当前状态机 README + 3 套 Excalidraw/PNG + builder |
| `docs/validation/v0.0.6/` · `docs/validation/v0.0.9/` · `docs/validation/v0.0.10/` | 历史基线；v0.0.9/10 Webots + PS5 控制视频/GIF/验证说明（当前 v13 在 v0.0.10） |
| `todo.md`, `version.txt` | 当前未解决问题 / 当前版本说明 |

头文件放各包 `include/<pkg>/...`，`src/` 只放 `.cpp`（静态测试会断言 RL `src/` 下无 `.h/.hpp`）。
C++17；RL 插件名 `rl_quadruped_controller/LeggedGymController`。

## 6. 模型与配置的关键事实

- **关节数由配置决定（v0.0.7 动态 DOF）**：controller 初始化参数 `joints` 是唯一来源
  （`N=joints.size()`）；manifest 的 `num_of_dofs` 必须 == N，`joint_order`/kp/kd/clip/default
  长度也按 N 校验；`stand_pos` 可省略（manifest 有 `default_dof_pos` 时），`down_pos` 仅 legacy
  FIXEDDOWN 需要。观测帧/命令/EMA/共享 fixed 状态均为动态 vector；不要再加回 12 常量或
  `std::array<...,12>`（Go2 只是 N=12 的一个实例）。唯一保留的 3 维/4 元数是 command/IMU
  物理语义，不是 DOF。
- `robot_control.yaml`：`policy_models.rl.folder=walk_natural`、`stand.folder=stand_up`、`down` 未配置。
  - `rl` = 主运动模型：stand_up 稳定后自动切它；换 `policy_models.rl.folder` + 资产，FSM 不变。
  - `stand` = 模型站立（getup）：仅 RL `stand_up` phase；当前是进入 RL/Action/fall recovery 的必需槽。
  - `down` 可选；未配置时 FIXEDDOWN 用 PD 轨迹。`inference_backend` 默认 `onnx`（可 per-slot/
    manifest 覆盖 pytorch/mnn），启动时 eager-load 全部 `policy_models.*`，运行时不切换。
  - 额外槽位只会被加载，FSM 只消费 `rl`/`stand`/`down`；多技能 FSM 是 todo 开放项。
- **`walk_natural`（v0.0.8 接入、当前权重 v13；旧权重不保留）**：来自用户自训 IsaacLab 3.1 `Go2-Walk-Natural-Proprio`；
  5 帧 × 45 维 = 225，`history_order: "term"`、`observations_history: [4,3,2,1,0]`，观测顺序
  `["ang_vel","gravity_vec","commands","dof_pos","dof_vel","actions"]`；`action_scale=0.25`，
  `rl_kp=25`/`rl_kd=0.5`，无 action clip、无 EMA，原始 commands（scale 1.0），
  `default_dof_pos=[0.1,0.8,-1.5,-0.1,0.8,-1.5,0.1,0.8,-1.5,-0.1,0.8,-1.5]`（per-leg）。
  **关节顺序是 per-leg FL,FR,RL,RR（与 controller `joints` 相同），不是 `stand_up` 的
  joint-type-major**（walk 任务 `joint_ordering: null` → Newton 默认；训练日志的
  `Resolved joint names ... JointPositionAction` 是 per-leg）。`stand_up` 仍是 type-major。
  `run_rl_pipeline_probe.sh` 前进命令为 `vx=0.5`；当前 v13 实测 MuJoCo 6 s body_x=2.018 m
  （~0.336 m/s）、无跌倒；**Webots 8 s smoke PASS 1.523 m**（低命令 v13：vx=0.2 后退、
  vx=0.3 仅 0.125 m/6 s，未验收）。`himloco` 是独立 legacy/后端测试资产，不再默认加载。
- **PS5 DualSense 手柄（v0.0.8）**：Windows 有 DualSense（USB VID_054C/PID_0CE6）；WSL2 无
  `/dev/input`、无 usbipd，因此用 `scripts/ps5_bridge_windows.py`（Windows 纯 ctypes HID report
  0x01）→ UDP 39876 → `scripts/tools/ps5_control_node.py`（WSL rclpy；`scripts/run_ps5_control.sh`）。
  **L2+Cross(X) 是状态相关站立/趴下共用键**：PASSIVE/FIXEDDOWN→StandUp Action；RL（stand_up/
  locomotion）→command2 FIXEDDOWN 趴下（取消 active goal；趴下后再按会起立）；订阅
  `/rl_quadruped_controller/{fsm_state,rl_phase}`；状态未到会 ignore+warning。L2+Circle=PASSIVE
  (command1)；L2+Square=FIXEDDOWN (command2)；L2+Triangle=cancel StandUp；左摇杆 vx/vy、右摇杆
  X=rz（标准 body 帧；deadzone 0.25；UDP 超时 0.35 s 零 twist）。一键
  `bash scripts/run_ps5_joystick.sh`（可 `--no-stack`/`--no-bridge`/`--rviz`/`--webots`/`--webots-headless`）；
  详见 [docs/joystick/ps5_joystick_contol.md](docs/joystick/ps5_joystick_contol.md)。未实测物理按键（bridge
  空闲 HID + 合成 UDP 全流程已测）、未测蓝牙/USB 外其它模式。
- **统一 `/control_input`（v0.0.8）**：`Inputs.msg = std_msgs/Header header + uint8 command +
  geometry_msgs/Twist twist`。标准 body frame：linear.x=vx 前后（+前进）、linear.y=vy 左右
  （+左）、linear.z=vz 上（guide debug/OCS2；RL 忽略）、angular.x/y=roll/pitch（仅 guide
  FreeStand）、angular.z=rz 旋转（+左转/CCW）。旧 `lx/ly/rx/ry` 与 `x=ly,y=-lx,yaw=-rx`
  已消失；RL `commands` 观测直接取 `[twist.linear.x, twist.linear.y, twist.angular.z]`。
  rqt/probe/keyboard/joystick 全部填 `header.stamp` + `frame_id="base"`。guide TROTTING 直接
  用 vx/vy/rz；FreeStand 用 angular x/y/z + vz；BALANCETEST/SWINGTEST 用 vx/vy/vz。
  静态契约 `test_unified_control_input_contract`；集成测试也迁到 vx/vy/vz/rz。
- stand_up manifest 要点：42 维/帧 × 5 帧 **term-major**（210），`history_order: "term"`；
  训练侧按关节类型分组的 `joint_order` 与控制器按腿顺序的 `controller_joint_order` 做 name
  remap；`action_scale=0.5`、clip ±5、EMA 0.6、kp=25/kd=0.5；改 config 时 onnx/pytorch 同步。
- gate 参数：`auto_stand_to_rl: true`、`stand_complete_gravity_z: -0.90`、
  `stand_complete_joint_error: 0.35`、`stand_complete_hold_seconds: 0.30`；
  `auto_stand_to_rl:false` 时 Action 会一直等（无 timeout，已知限制）。
- fall：`fall_recovery.enabled=true`、`gravity_z_threshold=-0.5`、`hold_seconds=0.4`、
  `damping_seconds=0.6`。
- 常见误改：不要加回 RL FIXEDSTAND/StateFixedStand/command 3→RL；不要改回 PASSIVE 直接
  stand_up（启动时可能站着，曾带倒）；PASSIVE 的 Action 走 FIXEDDOWN 安全路线；FIXEDDOWN
  dwell 1.8 s；command 1/2 优先并 abort Action；Action cancel 回 PASSIVE；共享
  `StateFixedDown` 不要破坏 guide 默认路径。
- 新状态/技能必须同步：PolicyTransition、controller、rqt、probe、static/gtest、
  docs/state_machine + 图、todo/version/validation。

## 7. 文档 / 图 / 验证维护

- **状态机**：[docs/state_machine/README.md](docs/state_machine/README.md) 权威；图在
  [diagrams/](docs/state_machine/diagrams/)：`go2_rl_fsm_overview`、`go2_rl_standup_entry`、
  `go2_rl_standup_action`（各 `.excalidraw` + `.png` + builder）。
- 重渲染：`python3 docs/state_machine/diagrams/build_diagrams.py`，再用
  `pnpm dlx @excalidraw/cli@1.4.0 render ... --scale 1.5`（Chrome 路径本机见 README）；
  改文案后检查溢出；也可在 <https://excalidraw.com/> 编辑导出 PNG。不要换成 mermaid 截图。
- **文档分类**：根 README 只做导航 + 演示 + 最短路径；细节写进对应分类文档并从
  [docs/README.md](docs/README.md) 登记。硬件/接口/通信细节写
  [hardwares/README.md](hardwares/README.md)（并同步包 README、静态契约与 todo）；
  quickstart/architecture/build_test/troubleshooting 各自维护，不在根 README 堆叠。
- 验证记录格式：`docs/validation/v0.0.10/README.md`（当前 Webots + PS5 控制视频、环境、实测、
  限制）；v0.0.9、v0.0.6 为历史记录；更早版本只在 git 历史。
- 改完检查：`git diff --check`、`python3 /tmp/check_all_md_links.py`（若在）、静态测试。
- 当前基线：12 packages（v0.0.6 为 10，v0.0.7 加 Webots，v0.0.8 加 G1 description）/ 45 colcon /
  38 gtest / 静态 20 / pytest 32 items。
- **G1**：改 `g1_description`、`HardwareUnitreeG1`、`passive_only` 或 `run_g1_passive.sh` 时，同步
  [g1_description README](descriptions/unitree/g1_description/README.md)、
  [docs/quickstart.md](docs/quickstart.md) §9、[docs/architecture.md](docs/architecture.md)、
  `tests/test_static_config.py` 的 `test_g1_passive_description_contract` 与 todo §9；记住
  WSL 用 eth4 而不是 lo。
- **Webots**：写/改 `hardwares/webots_quadruped_hardware`、`xacro/webots_control.xacro` 或
  `WEBOTS=true` 分支时，同步 [docs/webots.md](docs/webots.md)、包 README、`docs/quickstart.md` §8、
  `tests/test_static_config.py` 的 Webots 契约与 todo §8；smoke 步骤见包 README §6。

## 8. 当前已知问题（摘要；完整见 [todo.md](todo.md)）

- Action 无 timeout/retry；stand_up phase 最短 1.8 s 硬编码；`stand` 槽必需；command 3 不使用、
  FIXEDDOWN command 2 不站立；PASSIVE Action 先绕 FIXEDDOWN。
- 摔倒检测仅 RL locomotion + gz>−0.5 连续 0.4 s；无高度/接触；跳跃/爬楼可能误触；真实摔倒/
  任意极端姿态/真机未验收；无恢复统计/看门狗/重试。
- 随机摔倒演示 3/3 公开（+8 补充=11/11），但为 keyframe 注入，不是物理推倒；Load key 依赖
  WSLg/xdotool；生成器不自动查穿地（`--lift`）。
- rqt：仅 PASSIVE StandUp 点击/部分 probe 路径实测；趴下/速度/页面取消未逐项点测；速度锁存
  无 deadman；topic/namespace 写死；状态可能过期；无 GUI 自动化。
- 多技能 FSM、AS2-W、`lin_vel`、模型热切换、可视化观测、500 Hz CPU 基准、RL 纳入 pytest
  门禁、CI、真实 Go2/其他机型等均为开放项（todo.md）。
- **G1（v0.0.8 passive-only）**：只有 PASSIVE；无 G1 策略/站立/行走、无 fall recovery、无 StandUp；
  只支持 29-DoF（无 23-DoF/带手），只验证 MuJoCo + `unitree_hg`（eth4），Webots/真机未测；
  PASSIVE 下会倒；无自动弹力带；`LowState` CRC 未校验。
- **Webots（v0.0.9）**：base 物理接入已修复（Robot 自身 Physics + GPS odometer）；**旧权重**
  验证过 RL StandUp、`vx=0.5` 3 s 0.546 m + 停、PS5 L2+X 起立/趴下，`gui:=true` 启动/Go2 可见、guide
  可 active。**当前 walk_natural v13**：MuJoCo 6 s 2.018 m；Webots 8 s smoke PASS 1.523 m
  （低命令：vx=0.2 后退、vx=0.3 仅 0.125 m/6 s，未验收）；PS5 控制视频见
  `docs/validation/v0.0.10/`。**未测** `vy`/`rz`、低命令、fall recovery、随机摔倒、cancel、`mode:=fast`、
  长时稳定性、
  guide 运动、GUI 内逐项操作、与 MuJoCo 数值一致；**时间源（v0.0.10）**：Webots 默认 `/clock`
  仿真时间（8 s smoke 500/50/50 Hz sim；PS5 L2+X 全流程通过），MuJoCo 默认墙钟；PS5/探针等待窗口
  仍墙钟；`mode:=fast`、fall recovery/cancel、guide 在 sim time 下未复测；
  只有 12 关节 + IMU + GPS（无 foot_force/相机）；torque PD + 有限差分速度；calf maxTorque
  35.55 vs 训练 45.43 未调；无 pytest/CI 门禁；Webots 本体单独安装；Windows TCP 未适配。

## 9. 接手检查清单

1. `git status -sb` / `git log --oneline -5`：确认分支、未提交改动、最近 commit；不要覆盖
   用户/其他 agent 工作区改动。**Windows 会话若连 UNC 后连 `wsl.exe` 都无法启动，先读 §10，
   切到 C 盘本地 clone 再继续。**
2. 读本文件 → [README.md](README.md) / [docs/README.md](docs/README.md) →
   [docs/state_machine/README.md](docs/state_machine/README.md) → [todo.md](todo.md) →
   [docs/validation/README.md](docs/validation/README.md)；涉及硬件再加
   [hardwares/README.md](hardwares/README.md)，涉及 Webots 加 [docs/webots.md](docs/webots.md)。
3. `source scripts/env.sh && bash scripts/run_tests.sh -m "not integration"`；确认
   `pgrep -af 'unitree_mujoco|ros2_control_node|rqt_gui'` 无旧测试残留。
4. 改动只碰相关包；头文件放 `include/`；不要删 guide/OCS2；不要恢复 RL FIXEDSTAND；Gazebo
   已移除，不要加回；Webots 只按 docs/webots.md / 包 README 的已验证范围表述。
5. FSM/Action/模型改动后跑最低验证、更新文档/图/验证；新限制写入 todo。
6. 给用户：中文总结 + 文件链接 + 实测证据 + 未解决项；**等用户确认后再 push / 申请合并**。
   用户只提诉求时，按 §11 **自己跑仿真验证**，不要把运行仿真推回给用户。

## 10. Windows 会话 / WSL UNC 不可用时的 C 盘本地仓库工作流

> **2026-12-29 实际遇到**：Windows 侧 coding agent 的会话工作区连接了
> `\\wsl.localhost\Ubuntu-22.04\home\lsqy_robot\quadruped_ros2_control`，启动任何命令
> （包括 `wsl.exe`，即使把 cwd 设到 `$env:TEMP`）都在初始化阶段报
> `The network name cannot be found`。原因是执行环境在命令启动前会为已连接文件夹做权限初始化，
> 碰到 UNC 就整体失败；**不是 WSL 停了**（`wsl -l -v` 显示 Ubuntu-22.04 Running）。不要花时间
> “重启 WSL”：在**会话层面断开 UNC**、只连 C 盘本地 clone（或新开会话）即可。

### 10.1 两个工作副本

| 用途 | Windows 路径 | WSL 内路径 |
|---|---|---|
| Windows agent 工作区：读 / 改 / commit / push | `C:\Users\76730\Desktop\quadruped_ros2_control` | `/mnt/c/Users/76730/Desktop/quadruped_ros2_control` |
| ROS2 / Webots 构建、仿真、测试 | 不要用 UNC 当工作区 | `/home/lsqy_robot/quadruped_ros2_control` |

- 两个副本都是完整 Git 仓库，`origin` 同为 `https://github.com/LsqyRobot/quadruped_ros2_control.git`；
  通过分支 push/fetch 同步；不要用文件拷贝覆盖 `.git`。
- **C clone 用来编辑和提交；构建/测试仍在 WSL 原生仓库做**。`/mnt/c` 是 DrvFs，不适合
  `colcon build` / Webots 运行（权限、symlink、性能），也不要把 `build/install` 提交进去。
- 同一分支只让一个 agent 在一个副本里改；改完 commit+push 后再让另一个副本 fetch/pull。
  若两边都有未提交改动或已分叉，停止自动合并，先问用户；不要 force push、`reset --hard` 或覆盖
  别人的改动。
- 2026-12-29 建 C clone 时：`main=b7211c0`（PR #10 已合并 v0.0.10）；WSL 原仓库当时在 `v0.0.10`
  （`c858325`）且干净；`v0.0.11` 是新建的文档/工作流分支。实际以两边
  `git status -sb` / `git log --oneline -3` 为准。

### 10.2 会话侧的连接步骤（先做这个）

1. 不要在坏会话里反复执行 `wsl.exe` 或 `cd \\wsl.localhost\...`——命令在初始化阶段就失败；
   把 cwd 改到 `$env:TEMP` 也没用（已连接文件夹仍会被初始化）。
2. 在出问题的 agent 会话里**断开/移除** `\\wsl.localhost\Ubuntu-22.04\home\lsqy_robot\quadruped_ros2_control`
   这个 workspace/folder；最稳妥是**新建一个会话**，只连接 C 盘仓库目录。
3. 只连接：`C:\Users\76730\Desktop\quadruped_ros2_control`。**不要同时连接 UNC 和 C 盘路径**；
   不要把工作目录设成 `$env:TEMP`（它不是仓库）。
4. 在 C clone 里验证（纯 Windows，无需 WSL）：
   ```powershell
   Set-Location C:\Users\76730\Desktop\quadruped_ros2_control
   git status -sb
   git log --oneline -3
   Get-Content -LiteralPath AGENTS.md -Encoding UTF8 -TotalCount 5
   ```
   `git status -sb` 应显示 `## main...origin/main`（或你的分支）；中文应正常显示。
5. 此时 `wsl.exe` 通常恢复；在**以 C clone 为 cwd 的 PowerShell** 验证：
   ```powershell
   wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && git status -sb && git log --oneline -3"
   ```
   若仍不可用：不要继续折腾 WSL；在 C clone 本地编辑、commit、push，并明确告诉用户
   “本机 WSL 不可用，ROS/Webots 测试未跑”。切到 C clone 后不要再打开 UNC 路径。

### 10.3 建/重建 C clone（当前已存在；新机器或 clone 丢失时）

优先从 WSL 本地仓库 clone（本机已验证；Windows 直接 `git clone` GitHub 曾出现
`schannel ... server closed abruptly` / `early EOF`）：

```powershell
# 目标目录必须不存在
wsl.exe -d Ubuntu-22.04 -- git clone --no-hardlinks --branch main /home/lsqy_robot/quadruped_ros2_control /mnt/c/Users/76730/Desktop/quadruped_ros2_control

Set-Location C:\Users\76730\Desktop\quadruped_ros2_control
git remote set-url origin https://github.com/LsqyRobot/quadruped_ros2_control.git
git config core.autocrlf false
git config core.eol lf
git remote -v
git fetch origin --tags
git status -sb
```

- `--no-hardlinks` 的原因：源在 WSL 文件系统、目标在 `/mnt/c`。
- **必须 `remote set-url origin`**：否则 origin 还是 WSL 本地路径，push 不会到 GitHub。
- 也可在 GitHub 直连可用时 `git clone https://github.com/LsqyRobot/quadruped_ros2_control.git C:\Users\76730\Desktop\quadruped_ros2_control`，
  克隆后同样 `git fetch origin --tags`。
- 若目标已有 `.git`，不要删；先 `git status -sb` / `git remote -v`，能复用就复用。

### 10.4 日常操作：C clone 编辑 -> WSL 构建/测试

1. **开工确认两边状态**（C clone 用 PowerShell，WSL 用 `wsl.exe`）：
   ```powershell
   Set-Location C:\Users\76730\Desktop\quadruped_ros2_control
   git status -sb
   git log --oneline -3

   wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && git status -sb && git log --oneline -3"
   ```
2. **更新 main 并切工作分支**（按 §3：不直接改 main；新版本从 main 切 `v0.0.x`）：
   ```powershell
   git fetch origin
   git switch main
   git pull --ff-only
   git switch -c v0.0.11 --track origin/v0.0.11
   ```
   如果 `origin/v0.0.11` 还不存在：用 `git switch -c v0.0.11 origin/main` 创建，随后首次
   `git push -u origin v0.0.11`。已有同名分支时用 `git switch v0.0.11 && git pull --ff-only`。
3. **编辑**：直接改 C clone 的本地文件；Markdown/中文是 UTF-8（无 BOM）。Windows PowerShell 5 的
   `Get-Content` 默认编码会乱码，读文件要加 `-Encoding UTF8`；Python 用
   `open(..., encoding='utf-8')`。改前先 `git status -sb` / `git diff`，避免与另一个 agent 冲突。
4. **提交并推送**（C clone）：
   ```powershell
   git add -A
   git commit -m "简短说明"
   git push -u origin v0.0.11
   ```
   不要直接 push main；由用户 review 后合并（§3）。
5. **同步到 WSL 仓库**（首次切分支用 `-c`，之后 `git switch` + `pull`）：
   ```powershell
   wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && git status -sb && git fetch origin && git switch -c v0.0.11 --track origin/v0.0.11 && git pull --ff-only"
   ```
   WSL 仓库已有未提交改动时先停下（`git status -sb`），不要切分支覆盖；先 commit/stash 或问用户。
6. **在 WSL 跑测试**（必须从 `/home/lsqy_robot/quadruped_ros2_control` 执行；完整仿真验证见 §11）：
   ```powershell
   wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && source scripts/env.sh && bash scripts/run_tests.sh -m 'not integration'"
   wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && python3 /tmp/check_all_md_links.py"
   ```
7. **另一方向**（WSL 改了 -> C clone 同步）：先在 WSL commit+push，再在 C clone
   `git fetch origin && git switch v0.0.11 && git pull --ff-only`。两边工作树都干净时，
   `git rev-parse HEAD` 应一致；不一致先 fetch，不要强行覆盖。
8. **合并后**：两边都 `git fetch origin && git switch main && git pull --ff-only`；下一个版本从最新
   `main` 切新的 `v0.0.x`。旧分支保留，不要删。
9. 不通过 Git 的临时拷贝不要做；临时文件放 `C:\Users\76730\AppData\Local\Temp\`（WSL 内
   `/mnt/c/Users/76730/AppData/Local/Temp/`），不要污染仓库。复杂脚本写临时 `.py`/`.sh` 再交给
   WSL 执行（见 §4 小贴士）。

### 10.5 本机已知症状与对策

| 症状 | 原因 | 对策 |
|---|---|---|
| 连 `wsl.exe` 都报 `The network name cannot be found`，包括从 `$env:TEMP` 启动 | 会话连着的 UNC workspace 在命令初始化阶段失败 | 会话层断开 UNC / 新会话，只连 C clone；不要重启 WSL 或改 cwd 重试 |
| `wsl -l -v` 正常（Ubuntu-22.04 Running），但 Windows 文件 API 打不开 `\\wsl.localhost\...` | UNC 挂载/执行环境不支持 | 用 C clone；WSL 内路径只在 WSL 命令里用 |
| `Get-Content AGENTS.md` 中文乱码 | PowerShell 默认按 ANSI 读 UTF-8 | `Get-Content -LiteralPath AGENTS.md -Encoding UTF8` 或 Python UTF-8 |
| Windows `git clone` GitHub 报 `schannel ... early EOF` | TLS/网络中断；大仓库直连失败 | 用 §10.3 的 WSL 本地 clone；之后 Windows `git fetch` 已实测可用 |
| C clone 出现大量整文件 diff / CRLF 行尾变化 | Windows Git 默认 `core.autocrlf` 把 LF 转 CRLF（或 `/mnt/c` 构建改权限） | 先 `git diff --ignore-space-at-eol --stat` 看是否只有行尾差异；为空则 `git config core.autocrlf false; git config core.eol lf; git checkout -- .` 恢复；不要拷文件覆盖；构建回 WSL 原生仓库 |
| Windows `git pull` 卡住/超时或同步后整树变脏 | Git for Windows 的网络/CRLF 行为；本次遇到后改 WSL 侧恢复 | 用 WSL git 同步 C clone：`wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /mnt/c/Users/76730/Desktop/quadruped_ros2_control && git fetch origin && git merge --ff-only origin/v0.0.11"`；先确认本地无真实未提交改动 |
| 两边同一分支 HEAD 不一致 | 一边忘了 push/pull | 以 `git fetch origin` 为准同步；不要直接拷文件 |

## 11. 自主仿真 / 验证（Windows agent 从 C clone 出发）

> **用户只提诉求，agent 自己完成仿真验证**（如“验证新权重”“调这个参数”“查 vx=0.3 为什么后退”）。
> 期望流程：读要求 → 改代码/文档 → 同步/构建 → static → gtest → MuJoCo probe → Webots smoke
> → 记录证据/限制 → commit/push → 回报。不要回“你本地运行一下”。前提是 §10 已完成：会话只连
> C clone、`wsl.exe` 能从该 cwd 启动（已在 C clone cwd 实测 static 20 与 MuJoCo probe 成功）。
> 若 `wsl.exe` 仍失败，按 §10.2 先修会话工作区；没跑就明确说没跑，不要编造结果。
> **构建/仿真只在 WSL 原生仓库 `/home/lsqy_robot/quadruped_ros2_control` 跑**；C clone 只负责
> 编辑/commit/push。C clone 改完先按 §10.4 同步到 WSL 再验证。

### 11.1 最小验收流程（默认先跑这个）

从 C clone 同步到 WSL 后（§10.4 第 4/5 步），在 PowerShell（cwd = C clone）执行：

```powershell
# 0) 确认 WSL 仓库干净、分支正确
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && git status -sb"

# 1) 按改动重建（C++ / xacro / launch / msg / 模型 manifest 改动必须；纯 Markdown 可跳过）
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && source scripts/env.sh && bash scripts/build.sh"

# 2) 静态/契约（约 1-2 s；目标 20 passed）
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && bash scripts/run_tests.sh -m 'not integration'"

# 3) C++ gtest（目标 45 tests / 0 failures）
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+ && colcon test-result --verbose"

# 4) MuJoCo headless RL probe（自己启停 unitree_mujoco；domain 43；约 30 s）
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && bash scripts/run_rl_pipeline_probe.sh"

# 5) Webots headless smoke（StandUp + vx=0.5 8 s 前进/停止；默认 sim time；约 1-2 min）
wsl.exe -d Ubuntu-22.04 -- bash -lc "cd /home/lsqy_robot/quadruped_ros2_control && bash scripts/run_webots_smoke.sh"
```

验收标准（看输出最后 20 行和日志，不要只看 exit code）：

- `run_tests.sh -m 'not integration'`：`20 passed, 12 deselected`。
- gtest：`45 tests, 0 errors, 0 failures, 0 skipped`（`colcon test-result --verbose`）。
- `run_rl_pipeline_probe.sh`：`StandUp action: status=4 success=True`；
  `Policy observation pipeline stats (slot='rl'): updates≈500 Hz, sampled≈50 Hz, inference≈50 Hz`；
  日志 `build/rl_pipeline_probe/{mujoco,control}.log`。
- `run_webots_smoke.sh`：`PASS: Webots RL StandUp + /control_input vx walk + stop succeeded` 且
  `WEBOTS_WALK_OK body_x=... dist=...`；日志 `build/webots_smoke/{webots_launch,standup_action,
  walk_probe}.log`。默认应看到 `Time source: simulation` 与 `updates/sampled/inference = 500/50/50 Hz`
  （按仿真秒）；需要墙钟回退时用 `WEBOTS_USE_SIM_TIME=false bash scripts/run_webots_smoke.sh`。

### 11.2 按改动选验证范围

| 改动 | 至少跑 |
|---|---|
| 纯 Markdown / AGENTS / todo | `check_all_md_links.py`、`git diff --check`、`run_tests.sh -m 'not integration'` |
| controller C++ / FSM / 参数 | §11.1 全部（build + static + gtest + MuJoCo probe；涉及 Webots 路径/配置再加 Webots smoke） |
| 模型权重 / manifest（如 walk_natural） | static + MuJoCo probe + Webots smoke；记录 SHA-256 / ONNX parity（如适用） |
| Webots launch / `use_sim_time` / driver | build `webots_quadruped_hardware` + static + Webots smoke；必要时用 `WEBOTS_USE_SIM_TIME=false` 做墙钟回退对比 |
| guide / `controller_common` / 集成行为 | `bash scripts/run_tests.sh`（完整 32 项；需 WSLg/DISPLAY；约 4-5 min）；并按 §4 跑 guide 回归 |
| FSM / Action 安全行为 | §4 最低验证含 Action from FIXEDDOWN / PASSIVE / RL、cancel、强制 fall 阈值循环；当前只有 probe 全自动，其他手工项若没有脚本必须在回复/todo 里写明“未自动覆盖”，不要伪称通过 |

补充：

- 完整 pytest：`bash scripts/run_tests.sh`（32 项 = 20 静态 + 12 MuJoCo 集成；约 4-5 min；需要
  WSLg/DISPLAY）。若 `DISPLAY` 不可用，明确说明并按 §11.1 尽量跑，不把 WSLg 需求推给用户。
- 随机摔倒演示：`bash scripts/run_random_pose_demo.sh`（WSLg + xdotool；domain 55）；不是每次
  必跑，除非改动涉及摔倒/恢复演示。
- PS5 物理手柄/真实按键、GUI 内逐项点击不可自动化：相关验证用 PS5 合成 UDP 脚本或明确列为未测；
  不要声称测过。

### 11.3 并发、清理与失败处理

- **不要同时跑 MuJoCo 和 Webots**（默认 domain 0 / Webots 端口 1234）；不要和手动 rqt 栈并行。
  probe 默认 domain 43；`run_tests.sh` 43；随机摔倒 55；Webots 默认 0。
- 开始/结束检查 `pgrep -af 'unitree_mujoco|ros2_control_node|webots|rqt_gui' | grep -v pgrep`；
  有残留先按 [docs/troubleshooting.md](docs/troubleshooting.md) 清理，不要覆盖正在跑的别人栈。
- 偶发 FastDDS/spawner 发现慢：清 `/dev/shm/fastrtps_*`、`/dev/shm/sem.fastrtps_*` 与残留进程后
  重试一次；不要当成模型失败。旧 Action endpoint 残留时等约 10 s 再重试（见 todo/troubleshooting）。
- 两个脚本都自己启停 simulator/controller；失败也写日志，先 `tail` 日志再判断，不要只说“失败了”。
- 不要 `sudo apt install`、不要重启 WSL、不要改系统网络；只做仓库内修改和本进程清理。
- 不能跑/不能自动化覆盖的项，写进 [todo.md](todo.md) 和最终回复；仿真通过 ≠ 真机/任意姿态安全。

---

*本文件是 agent 入口索引，不是用户手册；功能细节以各目录 README 为准。*
