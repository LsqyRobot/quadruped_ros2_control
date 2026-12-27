# AGENTS.md — 智能体工程接手说明

> 给第一次接触本仓库的 coding agent：**先读本文件，再读状态机设计文档**，不要凭目录名或旧
> 验证记录猜当前行为。本文件是 v0.0.6（2026-12-27）的交接快照；行为以代码 +
> [docs/state_machine/README.md](docs/state_machine/README.md) 为准。
>
> 仓库：`LsqyRobot/quadruped_ros2_control`（fork 自 `legubiao/quadruped_ros2_control`）。
> 本机 WSL 路径：`/home/lsqy_robot/quadruped_ros2_control`；默认分支是 **`main`**。
> 当前特性分支：**`v0.0.6`**（基于已合并的 `main@5513e48` = v0.0.5）。最近的大改：
> `254a7bb` — **RL 控制器 3 状态 FSM + StandUp Action（无 FIXEDSTAND）**；其后追加
> `AGENTS.md`（`ce920fe`）、**随机摔倒站立演示**（v0.0.6 视频/GIF + 生成/演示脚本；
> 见 [docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md) §6）与
> **历史验证资料清理**（v0.0.1–v0.0.5 整个 `docs/validation/` 目录与旧 `docs/images/` 截图移到
> git 历史，当前工作树只留 v0.0.6；索引 `docs/validation/README.md`）。

## 0. 接手先读这些（按顺序）

| 顺序 | 文件 | 用途 |
|---|---|---|
| 1 | [docs/state_machine/README.md](docs/state_machine/README.md) | **当前状态机唯一权威说明**：3 状态、RL 内部 phase、StandUp Action、command 表、门限、时序、已知问题；文中有 3 张 Excalidraw 图 |
| 2 | [todo.md](todo.md) | 当前未解决/未验收问题（先看「已知问题 / 风险记录：v0.0.6」） |
| 3 | [version.txt](version.txt) | 版本历史与每轮做了什么（顶部是 v0.0.6） |
| 4 | [controllers/rl_quadruped_controller/README.md](controllers/rl_quadruped_controller/README.md) | RL 包实现细节：模型清单、槽位、观测/推理、FSM 改动 |
| 5 | [README.md](README.md) | 总入口、启动/测试、历史背景（**§0.7 是 v0.0.5 历史 4 状态设计；§0.8 才是 v0.0.6**） |
| 6 | [docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md) | v0.0.6 实测：Action、rqt、自动摔倒恢复、测试计数、**随机摔倒演示（§6，视频/GIF/方法/限制）** |
| 7 | [tests/README.md](tests/README.md) | pytest / gtest 结构与断言清单 |

**不要照抄的历史材料**：

- 旧 v0.0.5 的 4 状态（含 FIXEDSTAND）、旧 rqt 一键宏、旧 probe 的 `2→2→3` 流程，以及
  v0.0.3 的旧 probe 流程：这些验证记录已按用户要求从工作树移除，完整原文只在 git 历史
  `06b0906`（`git show 06b0906:docs/validation/v0.0.5/README.md` 等；索引见
  [docs/validation/README.md](docs/validation/README.md)）；不要按旧记录理解当前设计。
- `README.md` §0.7 之前关于 `FIXEDSTAND → RL`、`auto_stand_to_rl` 自动切 FSM 的描述属于旧设计。
- 当前进入 RL 用 StandUp Action（不是旧 `command 3`）。

## 1. 工程一句话

Go2 四足机器人（12 关节）在 **WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0 +
ros2_control** 下的控制栈：`unitree_guide_controller` 是旧 guide FSM（仍保留、仍可构建），
`rl_quadruped_controller` 是当前迭代重点（RL/多策略），`ocs2_quadruped_controller` 是保留但
**本机未安装依赖、未验收**的可选模块。**不要把 OCS2 模块删掉，也不要在当前验证中启动它。**

当前 RL 控制链（默认 ONNX；`posture` 由 FSM 管，`model` 由 `policy_models` 槽决定）：

```text
PASSIVE（阻尼 kp=0/kd=1） --command 2--> FIXEDDOWN（旧 PD 趴下，1.8 s dwell）
                                                │
              StandUp Action / 自动摔倒恢复 ───┴─→ RL stand_up（slot stand = stand_up ONNX）
                                                        │ 1.8 s 最短 + gate 0.3 s
                                                        ▼
                                                RL locomotion（slot rl = 主运动模型；当前 himloco）
```

## 2. 当前状态机（v0.0.6，不要改回旧设计）

**FSM 只有 3 个状态：`PASSIVE` / `FIXEDDOWN` / `RL`。RL 控制器没有 `FIXEDSTAND`。**
`FSMStateName::FIXEDSTAND` 仍在共享 enum 里，仅供旧 `unitree_guide_controller` 使用；
RL controller 不构造、不映射、不发布 `fixed stand`（`StateFixedStand.{h,cpp}` 已删除）。

| 状态 | 默认行为 | 命令/自动转移 |
|---|---|---|
| `PASSIVE` | `StatePassive`：kp=0、kd=1，command=0 | 仅 `command 2 → FIXEDDOWN`；`0/1/3` 保持；无 dwell |
| `FIXEDDOWN` | 旧 PD（无 `down` 槽；tanh 1.2 s → down_pos，1.8 s dwell 后才接受切换）；进入清 command=0 | dwell 后仅 `command 1 → PASSIVE`；`0/2/3` 保持；**`command 2` 不再去站立** |
| `RL`（复合状态，内部 phase） | phase `stand_up`（`stand` 槽 = stand_up ONNX）→ 稳定后 phase `locomotion`（`rl` 槽 = 主运动模型，当前 himloco；换 `policy_models.rl.folder` 可换模型，FSM 不变） | `command 1 → PASSIVE`；`command 2 → FIXEDDOWN`；`0/3` 保持 RL；无 dwell |

- `command 3` **不再使用**（旧 `2→2→3` 流程作废）；`PASSIVE`/`FIXEDDOWN`/`RL` 中发 3 都不改变状态。
- **StandUp Action**：`control_input_msgs/action/StandUp`；action
  `/rl_quadruped_controller/stand_up`；空 Goal；带 feedback / result / cancel。
  - `FIXEDDOWN` → 等 dwell → RL `stand_up`；
  - `PASSIVE`（无 fall pending）→ **先 FIXEDDOWN 安全趴下** → 1.8 s dwell → RL `stand_up`
    （启动时机器人可能仍站着，不能直接对站姿跑 getup）；
  - `PASSIVE`（fall pending）→ 接续阻尼到 0.6 s → RL `stand_up`；
  - `RL locomotion` → 先 `PASSIVE` 阻尼 0.6 s → RL `stand_up`；
  - `RL stand_up` → reject/abort；cancel → 回 PASSIVE；`command 1/2` 会 abort/覆盖 goal。
  - **Action success 只在 `stand_up` 稳定并已自动切到 locomotion（主模型）时返回**。
- 自动摔倒恢复：`RL locomotion` 中 `projected gz > −0.5` 连续 0.4 s（`command≠1/2`、无 action goal）
  → `PASSIVE` 阻尼 0.6 s → RL `stand_up` → 自动 `RL locomotion`。不经过 Action，没有 FIXEDSTAND。
- 稳定门限（在 `stand_up/config.yaml`，`config/onnx` + `config/pytorch` 同值）：
  `auto_stand_to_rl: true`，`gz ≤ −0.90` 且 `mean|q−q_default| ≤ 0.35 rad` 连续 0.30 s，
  **并且 stand_up phase 已运行 ≥ 1.8 s**（`PolicyState::min_dwell_ticks_`）。
- 状态反馈 topic（`transient_local`，切换 + 5 Hz）：
  - `/rl_quadruped_controller/fsm_state`：`passive` / `fixed down` / `rl`；
  - `/rl_quadruped_controller/rl_phase`：RL 时 `stand_up` / `locomotion`，非 RL 为空。
- 控制输入：`/control_input`（`control_input_msgs/msg/Inputs`，command + lx/ly/rx）；值锁存，
  进入 PASSIVE/FIXEDDOWN 时清 command=0；开始 stand_up 前 controller 清 command 与所有速度。
- rqt 页（`commands/rqt_rl_fsm_control`）：绿色 **StandUp Action** 按钮、阻尼/趴下/停止取消、
  仅 `RL · locomotion` 时可发速度；**没有“进入 RL”按钮 / 旧一键 command 宏**。

更细的逐 tick 判定、状态表、Action 流程图、边界条件见
[docs/state_machine/README.md](docs/state_machine/README.md)。**改 FSM 时先改代码 + 该文档 +
图 + 测试 + rqt + probe，保持一致。**

## 3. 与用户协作的约定

- 与用户用**中文**交流（文档也以中文为主）。
- **先 review、后推送/申请合并**：按用户 2026-12-27 的要求，功能改完后先把代码/设计文档交给
  用户浏览；**用户确认没问题后再 push / 创建 PR**，不要自行申请合并。
  - 用户未确认前：本地 commit、给出改动摘要、测试证据与未解决项即可。
  - 分支开发：`main` 是默认分支（用户口头可能说 master）；前一个分支合并后 `git fetch` 更新
    `main`，再从最新 main 切下一个 `v0.0.x` 分支。不要直接改 main，不要 force push。
  - 对比链接格式：
    `https://github.com/LsqyRobot/quadruped_ros2_control/compare/main...v0.0.x?expand=1`
    （不要发 `/pull/new` 链接）。
- 只聚焦 RL 控制器；guide/OCS2 模块保留，不为 RL 修改而删它们。OCS2 当前未验证，不要启动。
- 不要过夸验证：模拟里跑通 ≠ 真机/任意姿态安全。做完新功能要把未验收的点记进
  [todo.md](todo.md)（「已知问题 / 风险记录」），并更新 [version.txt](version.txt) 与
  `docs/validation/v0.0.x/README.md`。
- 用户不喜欢的命名/设计（例如 RL FSM 里出现 `FIXEDSTAND`）不要“顺手恢复”；先对齐预期。
- 用户会逐项看设计文档与图；图要保持 Excalidraw 风格、可编辑，不能只留 PNG 或 mermaid 截图。

## 4. 构建 / 运行 / 测试

```bash
cd /home/lsqy_robot/quadruped_ros2_control
source scripts/env.sh          # ROS2 Humble + workspace + FastDDS + Conan runtime（必须）

# 构建（Conan toolchain；10 个包，含 rqt_rl_fsm_control）
bash scripts/build.sh

# 快速静态/契约（约 2 s，17 项；不需要仿真）
bash scripts/run_tests.sh -m "not integration"

# 完整 pytest（29 项，12 项 MuJoCo 实机集成；需要 WSLg；会自己起停 sim/controller）
bash scripts/run_tests.sh

# C++ gtest（rl_inference + rl_quadruped_controller；v0.0.6 基线 44 tests / 37 cases）
colcon test --packages-select rl_inference rl_quadruped_controller --event-handlers console_direct+
colcon test-result --verbose

# RL 端到端 probe（domain 43；artifacts: build/rl_pipeline_probe/{control,mujoco}.log）
bash scripts/run_rl_pipeline_probe.sh

# 随机摔倒 → StandUp Action 演示（3 个随机姿态，seed 20261227；需要 WSLg + xdotool）
bash scripts/run_random_pose_demo.sh
# 产物：build/fallen_pose_demo/pose_0X/、build/random_pose_demo/pose_0X/metrics.json
```

手动运行：

```bash
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
# 另开终端（同一 ROS_DOMAIN_ID；默认都是 0）：
bash scripts/run_rqt_control.sh
# 或者直接给 Action：
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

- 环境：WSL2 Ubuntu 22.04、ROS2 Humble、MuJoCo 4.2.0、Conan 2.36.0、libtorch 2.5.0 /
  ONNX Runtime 1.18.1 / MNN 3.0.0。外部 `unitree_mujoco` 在
  `~/quadruped_deps/unitree_mujoco/simulate/build/unitree_mujoco`。
- **ROS domain**：`run_tests.sh` / `run_rl_pipeline_probe.sh` 用 `ROS_DOMAIN_ID=43`（可通过
  `QUADRUPED_TEST_ROS_DOMAIN_ID` / `QUADRUPED_RL_PROBE_ROS_DOMAIN_ID` 覆盖），unitree DDS 是
  domain 1；手动 launch / rqt 默认 domain 0。**rqt/action CLI 必须与 controller 同 domain**。
- `scripts/build.sh` 用 `--symlink-install`，包含 `rqt_rl_fsm_control`（ament_python）；
  不要漏掉它。`rqt_gui --list-plugins` 应发现 `rqt_rl_fsm_control.fsm_control.RlFsmControl`。
- 修改 FSM 后的最低验证：build + 静态 17 + colcon 44 + `run_rl_pipeline_probe.sh` +
  Action from FIXEDDOWN/PASSIVE/RL locomotion + cancel + 强制摔倒阈值循环；涉及 rqt 时实机
  点一次 StandUp 按钮并保存截图到 `docs/validation/v0.0.x/`。
- 全量 29 项 pytest 有 12 项 MuJoCo 集成；v0.0.6 本轮跑了静态 17 + colcon + 定向 probe/rqt，
  **没有重跑完整 29 项**；改 guide/common 代码时必须跑全量。

### WSL / 本机小贴士

- 从 Windows 侧调用 WSL：`wsl.exe -d Ubuntu-22.04 -- bash -lc "..."`；含 `$()`/引号/中文的
  复杂命令写成 `/tmp/*.sh` / `/tmp/*.py` 再执行（PowerShell 会吞引号/变量）。
  Windows PowerShell 管道 `| tail` 不可用，命令里别依赖 POSIX 工具；用 WSL 内部脚本。
- WSLg X11 对 OpenGL（MuJoCo）窗口抓屏得到纯黑；验证视频/截图用 **Windows 侧**截屏
  （`System.Drawing.CopyFromScreen`，窗口是 `msrdc` 的 “MuJoCo : go2 scene (Ubuntu-22.04)”）
  再拷贝回 WSL。rqt（Qt）窗口也可能落在副屏；用 Windows `EnumWindows` 按 `msrdc` pid
  找标题含 `rqt_rl_fsm` 的窗口，再 GetWindowRect 截图。
- 本机偶发 **FastRTPS 发现慢**：`spawner` 一直等 `/controller_manager/list_controllers`，
  controller 日志没有 `Configured and activated`。先清理残留：
  `pkill -x unitree_mujoco; pkill -f robot_description_republisher.py`，
  `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`；可在启动 controller 前后周期性重发
  `/robot_description`（`robot_description_republisher.py` 是之前放在 `/tmp` 的临时工具，
  未入库；需要时按 0.1 s 周期用 `std_msgs/String` 发 URDF 即可）。probe 的控制等待已放宽到 90 s。
  若仍失败：重启 controller launch（不要重复 kill 无关进程）。
- 测试/探针出错会在后台留下 sim/controller；下次前检查并清理：
  `pgrep -af 'unitree_mujoco|ros2_control_node|ros2 launch rl_quadruped_controller'`。
- 临时改配置做强制触发测试（如 `fall_recovery.gravity_z_threshold: -1.5`）后**必须恢复原值**
  并 `git diff` 检查；不要把 `-1.5` 留在 `robot_control.yaml`。
- 不要提交 `build/`、`install/`、`log/`、`.log`、`.typescript`；`.gitignore` 已覆盖日志/缓存。
  原始日志放在 `build/`，`docs/validation/` 只放摘要/截图/视频。
- **MuJoCo 随机姿态的坑（v0.0.6 演示踩过）**：hinge 关节的**实际角度 = `qpos − ref`**，
  `qpos0` 又初始化为 `ref`；所以把目标角度写进 `<joint ref="...">` 只改变 qpos0、物理初始角
  仍是 0。第一版随机姿态因此关节角没生效 + 基座高度穿地，机器人一启动就弹飞，出现大量
  假失败。最终做法是保持 refs=0，把随机姿态写进 **`<keyframe><key name="home" qpos="...">`**
  （已有 key 0），在 MuJoCo GUI 用 `Load key` 载入：`scripts/tools/random_pose_standup_demo.py`
  用 `xdotool` 点击窗口相对坐标 **(75, 540)**（client 1706×960）。换 window/UI 缩放要改
  `LOAD_KEY_CLICK`；`gen_fallen_pose_scene.py` 不自动检查穿地，换 seed 用 `--lift`。
- 随机姿态演示的媒体是用 Windows 端抓 MuJoCo 窗口帧（约 12.4 fps）+ ffmpeg 合成（WSLg
  OpenGL 下 x11grab 黑屏）；`Load key` 也是 WSLg/xdotool 演示工具，**不是产品接口**。演示
  脚本使用独立 `ROS_DOMAIN_ID=55` 并会清理旧 sim/controller，勿与手动 rqt 栈同时运行。

### 仓库媒体约定（用户要求，2026-12-27）

- **工作树只保留当前版本的验证视频/图**：当前是 `docs/validation/v0.0.6/`（rqt 截图、
  随机摔倒 MP4/GIF/contact sheet）与 `docs/state_machine/diagrams/`（当前 FSM 图）；
  另有功能/描述包资产（`.images/*` 机器人图、`descriptions/.../meshes` 纹理、模型图等）保留。
- **不要保留历史版本的验证资料**：v0.0.1–v0.0.5 的整个 `docs/validation/v0.0.x/` 目录
  （README/日志/JSON）与当时的截图/录屏、v0.0.1 的 `docs/images/*` 已全部移除；当前只保留
  `docs/validation/v0.0.6/` 与 `docs/validation/README.md` 索引。
  需要时从 git 历史找回：`git show 06b0906:<path>` / `git archive 06b0906 docs/validation`
  （06b0906 是清理前最后完整包含历史验证内容的提交；不要为此 revert 当前改动 / force push）。
  后续发版生成新版本验证资料后，同样删除上一版整个验证目录（含媒体）并在索引/验证记录写明
  git 找回方法。
- 原始抓帧/日志不入库（`.log`/`.typescript`/`build/` 被忽略）；视频/GIF/contact sheet 作为
  **当前版本**证据可以入库（注意 GitHub 单图建议 <10 MB；本次 GIF 约 6.6 MB）。

## 5. 代码地图（优先看哪些文件）

| 位置 | 作用 |
|---|---|
| `controllers/rl_quadruped_controller/` | 当前重点 RL 控制器 |
| &nbsp;&nbsp;`src/RlQuadrupedController.cpp` / `include/.../RlQuadrupedController.h` | 3 状态调度、StandUp Action server、fall recovery、`fsm_state` / `rl_phase` 发布 |
| &nbsp;&nbsp;`src/FSM/StateRL.cpp` / `include/.../FSM/StateRL.h` | 复合 RL 状态：`stand_up` ↔ `locomotion` phase |
| &nbsp;&nbsp;`src/FSM/PolicyState.cpp` | 策略 runner（观测/推理/动作）、stand_up 1.8 s + gate |
| &nbsp;&nbsp;`include/.../FSM/PolicyTransition.h` | command→FSM 映射（RL/DOWN；STAND_UP 仅内部） |
| &nbsp;&nbsp;`src/model/PolicyModelConfig.cpp`, `RLModelManager.cpp` | 模型清单解析、joint_order remap、eager load |
| &nbsp;&nbsp;`test/test_policy_state.cpp`, `test_model_manager.cpp`, `test_observation_pipeline.cpp` | gtest |
| `commands/control_input_msgs/` | `msg/Inputs.msg` + **`action/StandUp.action`**（接口变更要 build 该包） |
| `commands/rqt_rl_fsm_control/` | rqt page（Python 插件：`rqt_rl_fsm_control/fsm_control.py`；ActionClient + 状态订阅） |
| `libraries/controller_common/` | FSM 基类、`StatePassive`、`StateFixedDown`（RL 传 `allow_stand_transition=false`；guide 默认 true，**不要破坏 guide**） |
| `descriptions/unitree/go2_description/config/robot_control.yaml` | 控制器/槽位/fall_recovery 参数；`policy_models.{rl,stand,down}` |
| `descriptions/unitree/go2_description/config/{onnx,pytorch,mnn}/<model>/` | 模型 + `config.yaml`（stand_up 在 `onnx/stand_up`, `pytorch/stand_up`；无 mnn stand_up） |
| `libraries/rl_inference/` | Torch/ONNX/MNN 纯虚 `InferenceBackend` 抽象 |
| `libraries/quadruped_bringup/launch/mujoco.launch.py` | 共享单命令 launch（外部 sim + robot_state_publisher + controller_manager + broadcasters + controller） |
| `commands/keyboard_input/` | 旧 guide 键盘节点（RL 不用它；`/control_input` 共用） |
| `scripts/tools/rl_pipeline_probe.py` | 当前 probe：`PASSIVE → cmd2 → FIXEDDOWN → StandUp Action → RL stand_up → locomotion → 6s 前进`；包含“无 fixed stand”断言 |
| `scripts/tools/gen_fallen_pose_scene.py` | 随机摔倒姿态生成器：随机 base roll/pitch/yaw/x/y/z + 12 关节角（seed `20261227+101·i`），写入 MuJoCo keyframe 0；`--lift` 可抬高基座；输出 scene/pose.json/assets 链接 |
| `scripts/tools/random_pose_standup_demo.py` | 单姿态 runner：normal scene 起 RL locomotion → 换随机 scene → xdotool 点 MuJoCo `Load key` (key 0) → 立即 StandUp Action → 2.2s 保持/看是否复倒；写 `metrics.json` |
| `scripts/run_random_pose_demo.sh` | 一键生成 3 个场景并逐个跑 demo（ROS_DOMAIN_ID=55；会清理残留 sim/controller） |
| `docs/validation/v0.0.6/` | 当前实测记录 + rqt Action 截图 + 随机摔倒视频/GIF/contact sheet/metrics（§6） |
| `todo.md`, `version.txt` | 未解决问题 / 版本历史 |

构建/头文件约定：**所有头文件放在各自包 `include/<pkg>/...`，`src/` 只放 `.cpp`**
（静态测试会断言 RL `src/` 下无 `.h/.hpp`）。C++17；类/插件名 `rl_quadruped_controller/LeggedGymController`。

## 6. 模型与配置的关键事实

- `policy_models` 在 `robot_control.yaml`：`rl=himloco`、`stand=stand_up`、`down` 未配置。
  - **`rl` = 主运动模型**：stand_up 稳定后自动切它；以后替换主模型只改
    `policy_models.rl.folder` + 资产目录，**不改 FSM**。`rl` 是必需槽。
  - **`stand` = 模型站立（getup）**：仅 RL `stand_up` phase 使用；当前 v0.0.6 它是 StandUp
    Action / 摔倒恢复 / 进入 RL 的必需槽（缺失时 action server 不启动、RL 不可达，仅是已知
    兼容性限制，不是 bug）。
  - `down` 可选；未配置时 FIXEDDOWN 是 `StateFixedDown` 旧 PD。
  - `inference_backend` 默认 `onnx`（可 per-slot / manifest 覆盖 `pytorch`|`mnn`），**仅启动
    时选择，运行时不切换**；资产在 `config/<backend>/<folder>/`，模型目录里都有 `config.yaml`。
  - 新增模型/槽：把资产放进对应描述包 `config/<backend>/<folder>/` 并加 `config.yaml`，
    然后在 `robot_control.yaml` 配置槽/文件夹；`RLModelManager` 启动时 eager-load 全部
    `policy_models.*` 槽。FSM 当前只消费 `rl`/`stand`/`down` 三个绑定；额外槽不会被自动加
    状态（多技能 FSM 是 todo 未完成项）。
- stand_up manifest 要点：42 维/帧 × 5 帧 **term-major** 历史（210），`history_order: "term"`；
  训练侧按关节类型分组的 `joint_order` 与控制器按腿顺序的 `controller_joint_order` 做 name
  remap；`action_scale=0.5`、clip ±5、EMA `0.6`、kp=25/kd=0.5。改 `stand_up` manifest 时记得
  `onnx/stand_up` 与 `pytorch/stand_up` 两个 config 同步。
- stand_up stage/gate 参数在 `config/onnx/stand_up/config.yaml`：`auto_stand_to_rl`、
  `stand_complete_gravity_z: -0.90`、`stand_complete_joint_error: 0.35`、
  `stand_complete_hold_seconds: 0.30`。**`auto_stand_to_rl:false` 时 Action 会一直停在
  stand_up（当前无 timeout）**。
- fall 参数在 `robot_control.yaml` `fall_recovery`：
  `enabled: true`、`gravity_z_threshold: -0.5`、`hold_seconds: 0.4`、`damping_seconds: 0.6`。
- 当前状态机行为的常见误改点：
  - 不要在 RL 中加回 `FIXEDSTAND` / `StateFixedStand` / `command 3→RL`。
  - `PASSIVE` 调用 Action 会先 `FIXEDDOWN`（安全路线），**不要**为了“更快”改回直接对 PASSIVE
    跑 stand_up——启动 PASSIVE 时机器人可能仍站着，曾因此真实带倒。
  - `FIXEDDOWN` 的 dwell 是 1.8 s；旧 PD `StateFixedDown` 与 `PolicyState(DOWN)` 都按它。
  - `command 1/2` 优先于正在进行的 Action（abort）；Action cancel 回 PASSIVE。
  - 改 `StateFixedDown` 是共享代码（guide 也在用）；RL 通过构造参数
    `allow_stand_transition=false` 禁止 `command 2→FIXEDSTAND`，不要影响 guide 默认路径。
  - 新状态/新技能要同步：`PolicyTransition`、controller、rqt、probe、static/gtest、
    `docs/state_machine` + Excalidraw 图、`todo/version/validation`。

## 7. 文档 / 图 / 验证的维护

- **状态机文档**：[docs/state_machine/README.md](docs/state_machine/README.md) 是唯一权威；
  图在 [docs/state_machine/diagrams/](docs/state_machine/diagrams/)：
  - `go2_rl_fsm_overview`（3 状态 + RL phase + 入口/回退）
  - `go2_rl_standup_entry`（StandUp Action 按状态路径 → gate → locomotion）
  - `go2_rl_standup_action`（rqt / Action 时序）
  - 每张图都有 `.excalidraw` + `.png` + builder；**改图用 builder 或 excalidraw.com，再重渲染
    PNG，并同步改 README 的表/文字**。图不要换成 mermaid 截图或只留 PNG。
- 重新生成/渲染：

  ```bash
  python3 docs/state_machine/diagrams/build_diagrams.py
  # 官方 Excalidraw CLI v1.4.0（本机 pnpm；自动发现不了 Chrome 时加 --browser-path）
  pnpm dlx @excalidraw/cli@1.4.0 render \
    docs/state_machine/diagrams/go2_rl_fsm_overview.excalidraw \
    --out docs/state_machine/diagrams/go2_rl_fsm_overview.png --scale 1.5
  # go2_rl_standup_entry / go2_rl_standup_action 同理
  ```

  当前本机 Chrome：`C:\Program Files\Google\Chrome\Application\chrome.exe`。也可直接在
  <https://excalidraw.com/> 打开 `.excalidraw` 编辑后导出 PNG。
- 更新 `docs/state_machine/diagrams/build_diagrams.py` 时注意：它只用 stdlib Python；
  `DIAGRAM_OUT` 可指定输出目录；`Scene`/`card`/`note`/`arrow` 等 helper 的坐标是设计坐标，
  改文案后要重渲染检查是否溢出（之前出过 side note 文本溢出）。
- 验证记录格式：`docs/validation/v0.0.x/README.md`（改动摘要、环境、测试计数、实测时序、
  截图、已知问题）；**当前只保留 `docs/validation/v0.0.6/`**；历史 v0.0.1–v0.0.5 整个目录
  已移至 git 历史 `06b0906`（索引 `docs/validation/README.md`），不要当当前设计。
- 改完检查：
  ```bash
  git diff --check
  python3 /tmp/check_all_md_links.py   # 若本机没有该临时脚本，用 grep 检查相对链接
  ```
  还有 `tests/test_static_config.py` 的 RL/rqt/状态机契约断言。
- 文档计数随 gtest/colcon 变化：v0.0.6 基线 = 10 packages / 44 colcon tests / 37 gtest cases
  （model_manager 7、observation 6、policy_state 4、rl_inference 20）/ 静态 17 / pytest 29 items。
- 项目是中文为主；新增说明尽量写中文，图内可中英混排（Excalifont 无 CJK，中文用系统回退字体）。

## 8. 当前已知问题（v0.0.6，先看 [todo.md](todo.md) 详细版）

- StandUp Action **无 timeout / 自动重试**：`auto_stand_to_rl:false` 或门限不满足会一直停在
  `stand_up`；cancel / command 1/2 才能退出。
- stand_up phase 最短 1.8 s 是硬编码；仅有重力+姿态门限，没有 base height/足端接触。
- `stand` 槽必需；其他机器人/旧配置（无 stand 槽）下 RL 不可达、Action server 不启动。
- `command 3` 不再使用、FIXEDDOWN `command 2` 不再站立；旧 `2→2→3` 脚本必须改用 Action。
- 摔倒检测仅 `RL locomotion` + `gz > −0.5` 连续 0.4 s；跳跃/爬楼可能误触；自动恢复无
  失败重试；无 watchdog/急停。v0.0.6 的随机摔倒演示（3 个公开 uniform + 8 个补充
  near-down/default-tilt keyframe 样本，11/11 成功，默认门限 0.35）证明了 stand_up 可从
  多个随机姿态站起，但**是 keyframe 姿态注入、不是真实推倒动力学**；任意极端姿态、真实
  碰撞/楼梯/高台/真机仍未验收（见 validation §6）。
- rqt：只逐项点测了 PASSIVE 的 StandUp 按钮（另 probe 测了 Action 各入口/cancel）；趴下/
  速度按钮/页面取消未逐项点测；速度锁存无 deadman；topic/namespace 写死；GUI 无自动化测试。
- 完整列表与状态见 [todo.md](todo.md) 的「已知问题 / 风险记录：v0.0.6」。

## 9. 新 agent 快速检查清单

1. `git status -sb` / `git log --oneline -5`：确认当前分支、未提交改动、最近 commit；
   不要覆盖用户/其他 agent 的工作区改动（共享文件系统）。
2. 读本文件 → `docs/state_machine/README.md` → `todo.md` → `version.txt` 当前版本段。
3. `source scripts/env.sh && bash scripts/run_tests.sh -m "not integration"` 确认环境/契约
   （约 2 s）；再按需要跑 build / colcon / probe。
4. 确认 `pgrep -af 'unitree_mujoco|ros2_control_node|rqt_gui'` 没有旧测试残留；有则礼貌清理。
5. 改动只碰相关包；头文件放 `include/`；不要删 guide/OCS2；不要恢复 FIXEDSTAND。
6. FSM/Action/模型改动后，按 §4 最低验证清单实跑，再更新 §7 所列文档/图/验证。
7. 更新 [todo.md](todo.md) 的已知问题（不要把新限制藏起来），必要时更新 `version.txt`。
8. 给用户：**中文总结 + 改动文件/设计文档链接 + 实测证据 + 未解决项**；等用户确认后再
   push / 申请合并（PR 未确认前不要建）。`git diff --check`、link check 通过。
9. 若需要看旧上下文：`git log --oneline main`、`version.txt`、`docs/validation/v0.0.6/`；
   历史验证记录/旧媒体仅在 git 历史 `06b0906`（`git show`/`git archive` 取），不要用其中的
   `FIXEDSTAND`/旧 rqt 宏/旧 `2→2→3` 作为现状。

---

*本文件是给 agent 的入口索引，不是用户手册；详细功能说明以各目录 README 为准。*
