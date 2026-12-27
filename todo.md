# TODO — v0.0.6 未完成 / 未解决问题

- 对应版本：`v0.0.6`（2026-12-27，基于 `main@5513e48`；v0.0.5 已合并）
- 已完成事项摘要：[version.txt](version.txt)
- 当前状态机：**3 状态 `PASSIVE / FIXEDDOWN / RL`（无 FIXEDSTAND）+ RL 内部 `stand_up → locomotion` phase
  + StandUp Action** → [docs/state_machine/README.md](docs/state_machine/README.md)
- v0.0.6 实测记录：[docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)
- 当前 RL 架构/槽位/验证边界：[controllers/rl_quadruped_controller/README.md](controllers/rl_quadruped_controller/README.md)
- 历史：v0.0.5 的 4 状态设计（含 FIXEDSTAND）、旧 rqt 宏与 v0.0.1–v0.0.5 整个验证目录已按
  用户要求移至 git 历史 `06b0906`（v0.0.6 已取代；2026-12-26 的问题记录保留在 git 历史
  `0e21e83` / `todo.md` 旧版；验证记录索引见 [docs/validation/README.md](docs/validation/README.md)）。
- AS2-W 官方描述（v0.0.5 已导入）：[descriptions/unitree/as2w_description/README.md](descriptions/unitree/as2w_description/README.md)

## 已知问题 / 风险记录：v0.0.6（3 状态 FSM + StandUp Action，2026-12-27）

> v0.0.6 已按用户预期删除 RL 控制器的 `FIXEDSTAND`：FSM 只保留 `PASSIVE / FIXEDDOWN / RL`，
> stand_up 归入 RL 的内部 phase，并通过 **StandUp Action** 调用。旧的 v0.0.5 问题记录中
> “FIXEDSTAND 相关”项随之失效（见 git 历史）；下面列当前仍未解决/未验收的项。

### A. StandUp Action / RL stand_up phase / 3 状态 FSM

- [ ] **真实摔倒 / 任意倾倒未系统验收**：除固定 down 姿态→stand_up→loco 与强制阈值 −1.5
  的摔倒环外，v0.0.6 追加了随机摔倒演示（[validation §6](docs/validation/v0.0.6/README.md)）：
  keyframe 注入 3 个 uniform 随机姿态（公开视频）+ 8 个 near-down/default-tilt 补充样本，
  默认门限下 **11/11 成功**（3 个公开视频每段 2.41 s、2.2 s 无复倒）。但这是 **keyframe
  姿态注入，不是随机外力/真实推倒动力学**；只覆盖这些采样分布，任意极端姿态/楼梯/高台/
  真机仍未验收。一次错误地从 PASSIVE（仍站立）直接触发 getup 造成真实 Sim 倒地和自动恢复
  循环，随后已改成 PASSIVE→FIXEDDOWN 的安全路线并验证通过；这不是受控摔倒验收。
- [ ] **随机摔倒演示工具限制**：`scripts/tools/gen_fallen_pose_scene.py` 不自动检查穿地
  （换 seed 可用 `--lift`）；MuJoCo `Load key` 通过 xdotool 点击窗口相对坐标 (75,540)，依赖
  WSLg/MuJoCo UI 布局；runner 使用 `ROS_DOMAIN_ID=55` 并会清理残留 sim/controller；这些是
  验证/演示脚本，不是产品接口。视频由 Windows 端抓帧合成（WSLg OpenGL x11grab 黑屏），
  原始帧/抓帧脚本未入库，只提交 MP4/GIF/contact sheet/metrics。
- [ ] **Action 没有超时 / 自动失败重试**：`auto_stand_to_rl: false`、门限长期不满足或 stand_up
  一直起不来时，goal 会一直停在 `stand_up`；无 timeout、无自动 abort/retry、无失败诊断。
  当前只能 cancel（回 PASSIVE）或 command 1/2 覆盖。
- [ ] **stand_up phase 的最短 1.8 s 是硬编码**（`PolicyState` `transition != RL`），不是
  manifest 可配字段；`auto_stand_to_rl` / `stand_complete_*` 仍来自 stand_up config。
  gate 窗口/门限仅按固定场景调过，未按不同策略调参。
- [ ] **`stand` 槽成为必需项**：无 `policy_models.stand` 的旧配置下 StandUp Action server
  不启动、摔倒恢复不可用、RL 无法进入（`StateRL` 只打 warning，RL 路径不可达）。其他机器人
  描述包（a1/aliengo/go1/gazebo 等）的旧 RL 配置未适配；未做兼容性 fallback。
- [ ] **command 语义变更的兼容性**：`command 3` 现在不再进入 RL；FIXEDDOWN `command 2`
  不再去站立；旧 `2→2→3` 脚本/用户流程会失效。本仓库的 probe、rqt、docs 已改；外部脚本/
  说明需同步。
- [ ] **Action 并发边界未全部实测**：同时只接受 1 个 goal；auto stand_up 期间新 goal 会被
  abort；goal 在 WAIT_DOWN/DAMPING 时被 cancel/command 覆盖的分支逻辑实现了，但未逐条实机
  走完；没有 preemption/替换语义。
- [ ] **`FIXEDDOWN` 仍是旧 PD / 1.8 s dwell**：`down` 槽未配置（仍无趴下策略）；policy
  DOWN 路径未实测；Action 的 PASSIVE 安全路线会先绕 FIXEDDOWN（约 3.7 s），对已经趴着的
  PASSIVE 也这样；是否要更短路径需产品决定。
- [ ] **无恢复统计 / 安全动作**：无摔倒/恢复计数、Action result 汇总、bag/指标；无看门狗、
  急停、扭矩关断；PASSIVE 的“阻尼”是软件 kp=0/kd=1，不是硬件急停。
- [ ] **`rl` 主模型替换仅验证到配置层**：stand_up 成功后固定切 `rl` 槽；
  `policy_models.rl.folder` 换模型的设计成立，但还没有用第二套主模型完整实跑
  “stand_up → 新主模型 locomotion”。`rl` 槽不能像以前可选的 `stand` 那样缺省。
- [ ] **文档同步**：v0.0.5 验证记录/截图仍为历史 4 状态设计（已加“被 v0.0.6 取代”说明）；
  任何旧提及 FIXEDSTAND 的章节需以 docs/state_machine/README.md 为准。

### B. 摔倒检测 / 自动恢复（v0.0.6 仍保留）

- [ ] **检测量单薄**：仅 `RL locomotion` + command≠1/2 时，IMU `projected_gz > −0.5` 连续
  0.4 s；无 base height / 足端接触 / 关节姿态；跳跃、爬楼、高台边缘等大姿态动作可能误触，
  阈值/去抖需按技能调参。只在 `RL locomotion` 检测；`FIXEDDOWN`、`RL stand_up` 中摔倒不触发。
- [ ] **无高度/接触门限**：stand_up gate 用 `gz ≤ −0.90` + `mean|q−q_default| ≤ 0.35 rad`
  持续 0.30 s，并用 1.8 s 最短 phase 防早切；训练成功门里的高度/接触仍不可观测。
- [ ] **无恢复统计 / 无重试上限**：stand_up 失败即长期停留；无自动回 PASSIVE、告警或重试；
  无真实物理摔倒的系统测试（仅为强制阈值、一次误触发观察和 v0.0.6 keyframe 随机姿态演示）。
- [ ] **自动恢复与 Action 的并发**：自动 stand_up 中调用 Action 会被 abort；PASSIVE pending
  中 Action 会加入阻尼；这些分支部分测过但未做完整 concurrent 测试。
- [ ] **`fall_recovery.enabled:false`** 只关闭自动检测；手动 StandUp Action 仍会经过
  PASSIVE 阻尼（从 RL locomotion 调用时）；文档/使用者需知道。

### C. rqt 页面（Action 版）

- [ ] **实机只逐项验证了 green StandUp 按钮（from PASSIVE）**：另外 probe 验证了 action from
  FIXEDDOWN / RL locomotion / cancel；rqt 的 `趴下 FIXEDDOWN` 按钮、速度发送/停止、页面
  「停止移动 / 取消站立」的完整 UI 路径尚未逐项实机点测（controller 侧 cancel 已测）。
- [ ] **速度指令锁存、无 deadman/看门狗**：`/control_input` 最后值被 controller 保持；rqt
  关闭/崩溃/失联可能让狗继续按最后速度走，直到手动停止/切换状态；需要 controller command
  timeout 或 UI 持续重发+失联清零。
- [ ] **无连续摇杆 / 无快捷键 / 无急停按钮 / 无当前 command/速度回显**；速度发送仍为单次
  锁存；没有加速度平滑。
- [ ] **topic / namespace 写死**：`/control_input`、`/rl_quadruped_controller/fsm_state`、
  `/rl_quadruped_controller/rl_phase`、`/rl_quadruped_controller/stand_up` 都是绝对名，不支持
  多机器人 / namespace / controller 改名。
- [ ] **状态可能过期**：controller 停止/崩溃时页面保留最后状态，无在线心跳；重开需等新
  publisher 的 transient_local/5 Hz 更新；`rl_phase` 与 `fsm_state` 两 topic 之间可能短暂
  不同步（约 1 tick/刷新周期）。
- [ ] **rqt 无自动化测试**：目前只有静态契约 + 人工 xdotool 点击 + 截图；真实机器人桌面
  的 rqt 插件发现/依赖未验证。`ROS_DOMAIN_ID` 需与 controller 一致（默认 0，脚本不强制设置）。
- [ ] **旧 v0.0.5 rqt 的宏/“进入 RL”按钮被删除**：习惯旧流程的用户需要重新学习；页面无
  “一键 macro”回退。

### D. 之前已记录、仍开放的项

见下方「多技能 FSM」「AS2-W」「Guide/OCS2/其它」各节；与 v0.0.6 无关的未验收项保持原样。

## 策略布局 / 多技能 FSM 待办（v0.0.5–v0.0.6）


- [x] **训练结果/策略放描述包，启动方式不变**：模型目录 root = `<robot_pkg>/config`；
  `robot_control.yaml` 用 `policy_models.<slot>.folder` 声明；`on_init` 从参数 overrides
  动态发现所有 `policy_models.<slot>.*`（不再硬编码 `rl/stand/down`），启动时统一 eager-load；
  新增训练结果只需在对应描述包内加目录+槽位配置。已用临时 `stairs=himloco` 槽实跑验证加载
  （`configured slots: [rl=himloco, stairs=himloco, stand=himloco]`）。
- [x] **按推理类型分目录（v0.0.5）**：描述包内 `config/onnx/<model>/`、`config/pytorch/<model>/`、
  `config/mnn/<model>/` 各放 config.yaml + 对应权重；`robot_control.yaml` 的
  `inference_backend`（全局默认 `onnx`，或 per-slot 覆盖 `onnx`/`pytorch`(=`torch`)/`mnn`）
  选择类型目录，**仅初始化时读取**，不做运行时切换；`RLModelManager` 按类型目录解析
  `config/<type>/<folder>`。已实跑默认 onnx（`config/onnx/himloco/himloco.onnx`）以及改为
  `pytorch`（`config/pytorch/himloco/himloco.pt`）/`mnn`（`config/mnn/himloco/himloco.mnn`）。
- [ ] **多技能 FSM 映射**：额外槽位目前只被加载（`configured slots`），FSM 仍只绑定
  `rl`/`stand`/`down`；后续接入爬楼、跳高台、纯盲走等技能时，需要为它们定义 FSM 状态/
  command 映射/切换逻辑（以及在 AS2-W 上验证）。

## AS2-W（轮足）接入待办（v0.0.5）

> 用户已训练 AS2-W 的相关强化技能：**翻身站立、爬楼梯、跳高台、纯盲走**，希望集成进当前
> RL/FSM 控制器。官方 AS2-W URDF + STL 已导入 `descriptions/unitree/as2w_description/`
> （源：`unitreerobotics/unitree_ros` commit `be7cab1`，BSD-3-Clause）。官方只有 URDF/STL，
> 没有 AS2-W 的 MuJoCo MJCF、ros2_control 或 SDK 示例。

- [x] **导入官方 AS2-W 描述**：`as2w.urdf` + 18 个 STL + `LICENSE.unitree_ros`；16 actuated
  joints = 12 腿 revolute + 4 轮 continuous（`*_foot`），总质量 26.0kg；详见该目录 README。
- [ ] **AS2-W MuJoCo 模型 + `unitree_mujoco` 接入**：官方 `unitree_mujoco` 只有 `as2`（无轮）
  和 `go2w`，没有 `as2w`；需基于官方 URDF 建 MJCF/scene，或采用训练/社区模型（第三方
  `rl_sar` 有 as2w 模型/配置可参考，但非官方）。验证轮地接触、碰撞、home pose、IMU 与
  关节/轮传感器顺序。
- [ ] **16-DOF + 轮足 action/obs**：当前 `kProprioceptiveJointCount=12` 且仅位置 action；
  AS2-W 需要 16 维观测/动作：12 腿位置 + 4 轮速度（默认 ONNX，模型需提供 .onnx；
  参考 rl_sar：轮 kp=0/kd=1、
  action_scale=8.0，需以用户训练配置为准）。扩展 `ProprioceptiveObservation`/
  `PolicyModelConfig`/`PolicyState`/`RlQuadrupedController` 的维度、joint_order、默认姿态、
  kp/kd、torque limits，以及轮子的 velocity command 路径。
- [ ] **AS2/AS2-W 硬件接口**：官方低层使用 `unitree_hg` 的 `LowCmd_`/`LowState_`（`rt/lowcmd`/
  `rt/lowstate`），当前 `hardware_unitree_sdk2` 使用 `unitree_go`（Go2）；需要新接口/适配
  与轮电机索引、模式、关节映射。AS2-W SDK 需按官方 `AS2_SDK_Development_Guide`/
  `wheeled_sport` 接入（X/EDU 支持二次开发）。
- [ ] **AS2-W xacro / ros2_control / robot_control.yaml**：为 AS2-W 建 robot description
  包/launch、16 关节接口和控制器参数（`robot_pkg`、default pose、gains、commands）。
- [ ] **用户训练技能接入**：翻身站立（stand_up/recovery）、爬楼梯、跳高台、纯盲走策略的
  导出模型（TorchScript/ONNX/MNN）与 manifest（joint_order、观测/历史、action scale,
  default pose、kp/kd、torque limits、wheel action 语义）；设计 FSM/skill 切换（与
  stand_up→himloco 的下一轮任务衔接），并在 AS2-W 仿真/实机验证。
- [ ] **依赖/待用户提供**：训练策略文件与训练配置、AS2-W 训练所用 MJCF/URDF 与 joint order、
  AS2-W 实机 SDK/motor 映射；确认是否复用 `robot_lab` 的 AS2W 任务参数（如社区
  `rl_sar` 所述：16 DOF、obs 57、默认姿态 `[0,0.75,-1.5]×4+[0]×4`、增益 40/40/60 与
  2/2/3 等；这些来自第三方参考，需与用户训练配置核对）。

## Go2 翻身站立（stand_up / recovery）部署记录（v0.0.5 历史设计）

> **v0.0.6 已改为 3 状态 FSM + StandUp Action + RL 内部 stand_up→locomotion phase**；
> 本节保留 v0.0.5 的 4 状态（FIXEDSTAND）历史记录，当前实现/验收边界见
> [docs/state_machine/README.md](docs/state_machine/README.md) 与
> [docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)。

> 用户已提供 IsaacLab 3.1 Go2-GetUp-Mixed 训练检查点 `go2_getup_final.pt`（iter 1800）；
> v0.0.5 已部署为 `stand_up`，并在站立完成后自动切 `rl=himloco`。当前只验证了 MuJoCo 中
> 固定趴下姿态 → 自动翻身站立 → 自动切 RL 的链路；其余边界见下。

- [x] **接入 stand_up 模型**：导出 TorchScript（含 210 维 obs normalizer）→
  `config/pytorch/stand_up/policy.pt`；转 ONNX → `config/onnx/stand_up/policy.onnx`
  （opset 17，`observations`→`actions`，Torch vs ONNX max diff 4.8e-7）；两目录各带
  `config.yaml`；`policy_models.stand.folder: "stand_up"`，启动时与 himloco 一起 eager-load。
- [x] **观测/动作适配**：42 维/帧 × 5 帧 term-major 历史（210）；`history_order: "term"`；
  无 commands/lin_vel；`action_scale=0.5`、clip ±5、EMA α=0.6、首次从当前
  关节位置初始化；kp=25/kd=0.5；torque limits 23.7/45.43；`action_ema_alpha` 已实现。
- [x] **关节顺序 remap**：`scripts/inspect_env.py` 确认训练侧为按类型分组
  `FL_hip, FR_hip, RL_hip, RR_hip, FL_thigh, FR_thigh, RL_thigh, RR_thigh,
  FL_calf, FR_calf, RL_calf, RR_calf`；`config.yaml` 显式写 `controller_joint_order`
  （FL,FR,RL,RR 按腿）与 `joint_order`（训练侧）；`PolicyModelConfig` 按 joint name 生成
  `model_to_robot`/`robot_to_model`，观测/动作/默认姿态/增益双向 remap（gtest 覆盖）。
- [x] **“站立结束 → himloco”**：`auto_stand_to_rl: true` + `stand_complete_gravity_z:-0.90`
  + `stand_complete_joint_error:0.35` + `stand_complete_hold_seconds:0.30`；STAND 1.8s dwell 后
  同时满足直立与默认姿态误差持续 0.3s → 自动进入 RL（himloco）；command 1/2/3 仍可覆盖。
- [x] **链路实测**：默认 probe `configured slots: [rl=himloco, stand=stand_up]`；fixed down
  (PD) → fixed stand (stand_up ONNX) → 自动 RL (himloco)；getup 阶段 500/50 Hz 推理；监控
  关节平均误差 ~0.6→~0.09 rad、gz −0.996→−1.0；固定 down→站立→自动切换成功。
- [x] **摔倒检测 → 阻尼 → stand_up 自动恢复**：RL 中 IMU projected gravity z > −0.5 连续
  0.4 s → PASSIVE 阻尼 0.6 s → FIXEDSTAND（stand_up）→ 自动 RL（himloco）；command 1/2 可
  覆盖；参数在 `robot_control.yaml` 的 `fall_recovery.*`。强制阈值 −1.5 的状态机环实测通过；
  默认阈值下 himloco 前行未误触。
- [x] **无手柄 rqt 控制页（v0.0.5）**：`commands/rqt_rl_fsm_control` + `scripts/run_rqt_control.sh`；
  控制器发布 `/rl_quadruped_controller/fsm_state`（std_msgs/String，切换+5Hz，transient_local）。
  页面支持一键翻身站立（状态驱动 PASSIVE→FIXEDDOWN→stand_up→RL）、阻尼、趴下、进入 RL、
  停止/取消宏、RL 速度 ly/lx/rx 与停止。MuJoCo 实机点击一键站立通过（日志
  passive→fixed down→fixed stand→rl，页面状态同步）；`rqt_gui --list-plugins` 发现插件；
  旧截图已从工作树移除（git 历史 `06b0906` 可取）。阻尼/趴下/进入 RL/速度各按钮的
  逐按钮实机点测与手柄连续输入尚未做。
- [ ] **更全面验收**：尚未在 MuJoCo 复现任意倾倒/侧翻/楼梯/慢速平稳性；未有 base height/
  足端接触观测（自动交接/摔倒检测用 gravity + 默认姿态误差近似，是训练成功门的可观测
  子集）；未做真实物理摔倒触发与恢复的 MuJoCo 验证；未做真机验证；未测 stand_up 模型
  加载失败时的运行期 fallback（失败会 on_configure ERROR）；大幅跳跃/爬楼姿态是否误触
  摔倒阈值需实测调参。
- [ ] **stair/high-platform/blind-walking 多技能 FSM**：用户训练的其它 AS2-W 技能尚未
  提供资产/manifest；需定义 FSM 状态/command 映射（当前仅 rl/stand/down 三槽被 FSM 使用）。
- [ ] **down / 慢速受控 / 任意倒地恢复策略**：`down` 仍未配置（FixedDown 旧 PD）；当前
  stand_up 已覆盖翻身起身，但未做“慢速平稳”专项验收。

## 0. v0.0.3 本轮已完成 / 新遗留

已完成（详见 version.txt / docs/validation/v0.0.3）：
- 单命令 `ros2 launch <controller> mujoco.launch.py`（共享 `quadruped_bringup`；guide/RL/OCS2
  wrapper；`start_sim` 默认 true；`run_control.sh` 同步自动起 sim）。
- RL 500 Hz 本体观测 → 50 Hz 带锁采样/队列/推理流水线（100 帧 ring；线程安全；
  `ObservationSource`/`ProprioceptiveObservation`/`ObservationQueue<T>`/`ObservationHistory`）。
- `rl_inference` 纯虚推理后端 + Torch/ONNX/MNN 可选后端，YAML `inference_backend` 选择。
- 500 Hz 频率统一：controller_manager/guide/RL=500；unitree_mujoco bridge `bridge_rate_hz`
  （默认 500、可配置、patch/setup_env/launch 已接）；实测 IMU≈500 Hz、joint_states≈500 Hz。
- 构建 9 包；RL pipeline probe 500/50/50；rl_inference gtest 4/4 suites、RL observation gtest 5/5。

v0.0.4 新遗留 / 待下一轮：
- [x] **模型驱动的 FixedStand（默认）**：新增通用 `PolicyState`/`PolicyTransition`；默认
  robot_control.yaml 配 `rl=himloco`、`stand=himloco`，FixedStand 直接调用 himloco；dwell≈1.8s。
  **注意**：himloco 是快速 locomotion 策略，非慢速受控起立，不能从倾倒状态翻身站起；
  未做稳定站位验收。
- [x] **模型驱动 FixedDown（可选路径）**：配置 `policy_models.down` 后 FixedDown 由 PolicyState
  驱动，未配置回退旧 PD；已用临时 stand=legged_gym、down=robot_lab 验证链路。
- [x] **专属 stand_up 策略**：v0.0.5 已部署 `stand_up`（Go2-GetUp-Mixed）并在站立完成后
  自动切 himloco；`down` 仍未配置（FixedDown 旧 PD）；慢速平稳/任意倾倒/楼梯/真机验收待做
  （见上方部署记录）。
- [ ] **`lin_vel` 观测源**：旧 Estimator 删除后没有 base linear velocity；`PolicyModelConfig`
  拒绝 `lin_vel/base_lin_vel`。若后续训练工程需要，需独立 odometry/状态源接入。
- [ ] **多策略切换验收**：已验证 `rl` 槽（himloco 三后端/后端 override）及临时 stand/down
  槽位的 FSM 全流程；尚未验证真实 stand/down 策略的姿态/时序/切换恢复。模型只在启动时
  一次性加载，无运行时 unload/reload；如需在状态内切换同一槽的模型，需要扩展 FSM 槽位。
- [ ] **模型 action/dof 顺序分离**：当前一个 `joint_order` 同时用于 action 输出与 dof 观测；
  若某训练工程两者索引不同，需要拆成两个 manifest 字段。
- [ ] **其它模型 ONNX/MNN 转换**：himloco/legged_gym/robot_lab/stand_up 已有 ONNX + PT；
  只有 himloco 有 `.mnn` 资产。
- [ ] **策略质量/长时稳定性**：各模型均未完成类似 guide 的步态/姿态/耐久验收。

- [ ] **OCS2 可选模块（保留但不当前验证）**：OCS2 controller 注册、参数、共享 bringup 选项
  与旧资源均保留；当前 29 项 pytest/smoke 与 RL probe **不运行 OCS2**。本机仍缺 OCS2 依赖、
  未构建/未实跑；如后续要启用 OCS2 单命令，再单独装依赖验收。

- [x] **ONNX 默认 + 当前模型转换**：v0.0.5 起默认 backend = `onnx`
  （`robot_control.yaml` + 代码默认值）；`himloco` / `legged_gym` / `robot_lab` 的 `.pt` 均已
  转为 `config/onnx/<model>/` 下的 `.onnx`（opset 17，`observations`→`actions`），原 `.pt` 放
  `config/pytorch/<model>/`，`himloco.mnn` 放 `config/mnn/himloco/`；初始化时加载所选类型目录；
  Torch vs ONNX 最大绝对误差 1.3e-6 / 2.4e-6 / 7.6e-6；默认 RL probe 实测 `backend=onnx`、
  500/50 Hz、300 次推理通过；静态测试断言默认 onnx 及 config/{onnx,pytorch,mnn} 布局。
- [ ] **MNN 转换补齐**：目前只有 `himloco` 有 `config/mnn/himloco/himloco.mnn`；
  `legged_gym`/`robot_lab` 仅 ONNX + PyTorch。
  **仍未验证策略质量、长时稳定性**。
- [ ] **视觉/深度观测量**：只保留 `ObservationSource` 纯接口 + 泛型 `ObservationQueue<T>`；
  尚未实现相机/深度源（10/50 Hz）、跨源时间对齐/融合、图像预处理；推理仍固定 50 Hz。
- [ ] **观测窗口语义**：500 Hz × 100 帧 ring = 0.2 s，满后覆盖最旧帧（`obs_dropped` 是被覆盖
  旧帧计数，不是丢失错误）；若训练需要 50 Hz × 100 帧（2 s）或更长历史，需按模型重新设计。
- [ ] **RL 推理后端/依赖自动化**：libtorch/onnxruntime/MNN 目前手工装在 `~/quadruped_deps`
  （`inference_env.sh` 可选）；setup_env 尚未自动安装这些可选依赖，需补安装脚本/CI/版本锁定。
- [ ] **500 Hz 下 CPU/稳定性未重新基准**：v0.0.2 的 CPU A/B 是 1000 Hz 数据；500 Hz 下需重跑；
  TROTTING 安全输入包络依旧，不宣称任意输入稳定。
- [ ] **`use_rl_thread: false` 同步降级路径**：代码保留但未单独实跑验证；默认 threaded 已验证。
- [ ] **`/joint_states.name` 顺序**：仍由官方 broadcaster unordered_map 决定（v0.0.2 笔记保留）。
- [ ] **统一测试入口未覆盖 RL**：RL pipeline/后端目前由 gtest + 手工 probe 验证，尚未加入 pytest
  自动门禁；`scripts/run_tests.sh` 仍为 guide 29 项 + 20 项 smoke。
- 历史记录：git 历史 `06b0906`（旧 `docs/validation/v0.0.1/` 等）· [v0.0.1 TODO 存档（36adc25）](https://github.com/LsqyRobot/quadruped_ros2_control/blob/36adc25/todo.md)
- 说明：v0.0.1 已解决的事项（Humble 回移、MuJoCo 3.3.3 → 4.2.0 升级、依赖安装自动化、
  基础验收）不再重复；下面只列仍未完成、未验证或做得不够好的事项。

## 1. TROTTING 稳定性与控制安全（最高优先）

- [ ] **长时/高速侧移与转向偶发失稳**：完整测试套件多次运行中，TROTTING 在
  `lx=±0.45 × 2.0 s`、`rx=±0.45 × 2.0 s` 等较大输入下偶发倒地（roll 可达 π）；
  同一输入在不同运行/不同前置动作后表现不一致。当前回归测试使用已验证的安全包络
  （yaw `rx=±0.45 × 1.2 s` 的最小可步进命令；lateral `lx=±0.35 × 1.8 s`），且
  六个方向测试各自重启仿真/控制器，不能据此宣称大步/长时运动已稳定。
  需要：系统扫参（速度/持续时间/增益）、检查步态相位与足端滑动、加入跌倒检测与
  自动切 PASSIVE/安全停控；目前仅仿真验证。
- [ ] **从 TROTTING 回到 FIXEDSTAND 时基座可能继续 yaw 漂移**：实测 yaw 后回站时
  可观察到约 0.3 rad 的基座 yaw 变化（FIXEDSTAND 只做关节位置控制，不做姿态闭环）。
  这会影响连续转向/侧移后的测试复现，需增加姿态保持或过渡平滑。
- [ ] **yaw 指令死区**：`StateTrotting::checkStepOrNot()` 要求 `|d_yaw_cmd| > 0.20`；
  `|rx| < ~0.4` 时不会起步（表现为无转向响应），本次测试已记录该边界。需要明确
  文档化或改输入映射/阈值，避免用户误以为舵机无响应。
- [ ] **连续模式切换的物理状态**：连续测试表明同一组输入在不同前置模式后结果不稳定；
  测试通过“每个方向重新启动”“不把跨模式连续性当作已验收”规避。需要明确的过渡
  策略与跨模式回归用例。
- [ ] **启动瞬态**：控制栈处于 FIXEDSTAND 时热重启 unitree_mujoco，曾观察到基座初始
  倒地（rpy≈π、z≈0.016）；之后同一操作复测未复现。建议先启动仿真器再启动控制栈
  （默认 PASSIVE），或重启后先发 command=1 回到 PASSIVE 再站立；需根因分析/保护。
- [ ] **跌倒检测、急停与安全限位**：没有姿态/高度异常自动切 PASSIVE 或停控；真实 Go2
  的安全策略、急停与限位未实现。
- [ ] **未覆盖的控制器模式**：FREE STAND、SWING TEST、BALANCE TEST、前进/后退/侧移/
  转向已有功能回归，但只测小/中等输入、短时；跌倒恢复、极限输入、长时间耐久
  （30+ 分钟）、重复进入/退出的稳定性仍未验证。

## 2. 控制器/硬件接口的 v0.0.1 遗留问题

- [ ] **Executor / CPU 进一步优化**：v0.0.2 已把默认 executor 切为
  SingleThreadedExecutor（`quadruped_control_node`）并提供 1 行/秒 CPU 日志与
  single/multi A/B 基准（`scripts/executor_cpu_benchmark.py`）。实测 controller
  线程数 **45→22**，但 CPU 基本持平：FIXEDSTAND 整栈 76.96% vs 75.43%，TROTTING
  80.68% vs 80.83%（占单核，n=24，差异在 ±1–2 pp 噪声内）；1000 Hz 更新线程、
  unitree_mujoco（~32% 单核）与 robot_state_publisher（~8% 单核）才是 CPU 大头。
  若目标是显著降低 CPU，需要单独评估 `controller_manager.update_rate`（现 1000 Hz）、
  `robot_state_publisher` 发布频率和仿真渲染设置，并重新验证控制稳定性；本次没有
  改这些参数。详见 `docs/validation/v0.0.2/executor_cpu_comparison.md`。
- [ ] **DDS 回调与控制器线程安全**：`HardwareUnitree` lowstate/highstate 回调与
  `read()`/`write()` 无锁访问 `low_state_`、`high_state_`；`CtrlInterfaces::control_inputs_`
  也由订阅回调写入、控制器更新线程读取。需要锁 / 原子快照 / 双缓冲。
  本次 pytest 7 个控制会话中有 1 次在测试全部 PASS 后的 SIGINT 停栈阶段出现
  CycloneDDS-C++ `EntityDelegate::prevent_callbacks()` 断言/backtrace，进一步说明回调/析构
  生命周期需要整理；该次不影响测试结果，未修复（原始会话日志未入库，见 v0.0.2 摘要）。
- [ ] **断连、过期数据与健康状态**：无“仿真器未启动 / 状态超时 / 连接断开”处理；
  `read()` 始终返回 OK，可能使用旧状态或零值。需要超时检测与安全行为。
- [ ] **Go2 写死假设**：12 电机、4 足力、IMU 字段、关节顺序写死在硬件接口、FSM 与
  KDL 模型；适配其它机型前需 profile 化。
- [ ] **初始化/清理隐患**：`HardwareUnitree::on_init()` 调用了两次
  `SystemInterface::on_init()`；`CtrlInterfaces::clear()` 未清 odometer 接口，IMU
  清空两次。
- [ ] **FSM 时序/命令语义**：下蹲/站立过渡依赖 `frequency_ * 1.2`、`percent_ < 1.5`、
  200 Hz 等常量；模式切换依赖重复按键和约 2 秒等待。应参数化时长，改用显式状态/
  命令边沿接口；本次 pytest 也需按这些时序等待。
- [x] **遗留调试输出**：v0.0.4 已删除 `Estimator.cpp`、`QuadrupedRobot.cpp` 等旧估计器栈，
  相应 stdout 调试输出随之移除。
- [ ] **键盘遥控体验**：松键后速度保留（须按空格归零）；`keyboard_input` 使用 10 kHz
  定时器 + 字符轮询，`reset_count_` 较脆；需要按键释放归零/平滑限速并降低轮询开销。
- [ ] **控制参数与建模质量**：`robot_control.yaml` 未显式给出经充分验证的站立/步态
  参数（stand_pos 仍依赖 `UnitreeGuideController.h` 默认值）；步态时序、增益、
  足端接触、KDL 动力学需要系统调优。
- [ ] **传感器链路只验证“存在”**：`foot_force` / `odometer` 状态接口已导出，但
  控制器/广播器未消费；足端力阈值、IMU 噪声/漂移、里程计精度与坐标系未验证。

## 3. MuJoCo 4.2.0 升级的未完成项

- [ ] **默认关节顺序切换后的遗留**：已验证的 Go2 guide 路径（xacro/ros2_control/
  YAML/内部/hardware 映射）已统一为 FL, FR, RL, RR；`urdf/robot.urdf`（OCS2 用的
  旧静态 URDF）、`xacro/gazebo.xacro`、`config/gazebo.yaml` 等未验收路线仍可能为
  旧顺序，OCS2/RL/Gazebo 未适配。`/joint_states.name` 顺序由官方
  `joint_state_broadcaster` 的 `unordered_map` 决定，不保证；需要严格有序时需
  替换/包装 broadcaster。（v0.0.4 已删除旧 Estimator；RL 联合顺序改由模型 manifest 的
  `joint_order` 适配。）

- [ ] **补丁维护**：`scripts/patches/unitree_mujoco_mujoco_4.2.0.patch` 是本仓库维护的
  兼容补丁（simulate.cc / simulate.h，/opt/mujoco-4.2.0 已安装验证）；上游
  unitree_mujoco@ace9423 不包含它，后续升级 MuJoCo/unitree_mujoco 需重新评估。
- [ ] **默认 `ccd_iterations` 变化**：3.3.3 默认 50，4.2.0 默认 35；Go2 短暂测试未观察
  到差异，未做长时间/高动态对比，也未显式设置回 50；需要决定是否固定。
- [ ] **GUI/UI 信息时代差**：4.2.0 新增 `sleep_tolerance`/`fricmix`/`solmix`/
  `disableactuator`/`sdf_iterations`/`sdf_initpoints` 等选项，unitree_mujoco 的 UI
  仍是 3.3 时代（缺新控件、仍显示废弃 SDF Init）；本次不扩补丁，仅记外观差异。
- [ ] **仅验证 Go2 + 默认 `scene.xml`**：其他机型、地形、摩擦/质量变化、传感器与
  感知控制未验证；`jstest` 虽编译未实际运行；只读探针只取 Go2 字段。
- [ ] **无头/自动截图**：集成测试与验收需要 WSLg `DISPLAY`；WSLg 下 X11 截图是黑图，
  仍靠 Windows CUA 手工截图；无 Xvfb/EGL offscreen 与自动截图/视频方案。

## 4. Conan 2 的边界与未完成项

- [ ] **只覆盖两个外部 native SDK**：`mujoco/4.2.0` 与
  `unitree_sdk2/2.0.0+be1afa8`（含 bundled CycloneDDS 0.10.2）；ROS2/ros2_control/
  pluginlib/backward_ros、Boost/glfw/yaml-cpp/fmt/X11、apt 与 colcon 不变。
  `unitree_mujoco` 仍是外部 pinned 源码 + 仓库补丁，不是 Conan 包。
- [ ] **仅 Linux x86_64**：两个 recipe 显式拒绝其它平台；aarch64 未验证。
- [ ] **无干净机器/CI 安装验收**：本次验证了干净 `CONAN_HOME` + 工作区副本的远程
  下载/lock/verify，以及本机完整 setup_env（从零清 build 后）→ build → pytest；
  未从全新 Ubuntu 22.04 镜像/CI 跑过整套 `setup_env.sh`；apt 版本未锁定，不能保证
  Ubuntu/ROS apt 源未来更新后的完全可复现。
- [ ] **旧 /opt、/usr/local 依赖仍在**：v0.0.2 不再写入 /opt/ldconfig，env.sh 会
  优先 Conan 并移除 `/opt/{unitree_robotics,mujoco}/lib`；本机旧 `/usr/local` 的
  unitree_sdk2 / MuJoCo 3.3.5 文件与旧 ldconfig 配置未删除。全新机器（从未装过 /opt）
  流程未单独跑通验证；迁移时建议手工清理旧文件并重跑 ldd 检查。
- [ ] **绝对缓存路径**：`build/conan` 的 toolchain/runenv 与已安装 RUNPATH 含
  `~/.conan2` 绝对路径；执行 `conan cache clean` / 移动 `CONAN_HOME` / 换用户后必须
  重跑 `scripts/conan_install.sh` 并重新构建。
- [ ] **lock 粒度**：`conan/conan.lock` 锁 recipe revision，不锁二进制包 revision；
  package id 由 os/arch 决定。改 recipe 后必须 `CONAN_RELOCK=1 bash scripts/conan_install.sh`。
- [ ] **RMW 约束**：控制器进程不可使用 `rmw_cyclonedds_cpp`（与 unitree_sdk2 自带
  CycloneDDS 冲突）；env.sh 固定 FastDDS。unitree_sdk2 package_type=unknown，recipe
  依赖显式 runenv 注入 `LD_LIBRARY_PATH`，升级 recipe 后需重新验证。
- [ ] **CMakeLists 的 /opt fallback 未删除**：`hardware_unitree_sdk2` 与
  `unitree_mujoco` 的 CMakeLists 仍带旧 `/opt/unitree_robotics` 追加查找；Conan
  toolchain 优先级更高所以实测无误，但属于 fail-open，建议后续 gate 或删除。

## 5. 测试与工程化

- [ ] **无 CI 门禁**：新增 `tests/` + `scripts/run_tests.sh`（29 项，约 4–5 分钟，
  需要 WSLg）；未接 GitHub Actions，无 C++ 单元测试、静态检查门禁或自动覆盖率要求。
- [ ] **测试覆盖边界**：集成测试只覆盖正常路径与小/中等输入；故障注入（仿真器退出、
  DDS 断连、controller_manager 重启、话题丢失、重复启动）、长时耐久、内存/CPU 泄漏、
  CPU 负载/实时性扰动未测。阈值与 Go2 参数写死。
- [ ] **测试隔离靠重启**：六个 trot 方向测试各自重启仿真/控制器以规避 v0.0.1 步态的
  状态敏感性；每次约 8–10 s，总时长约 4–5 分钟。这是稳定性/调参未解决的权宜之计，
  不是“连续运动稳定”的证明。
- [ ] **单实例限制**：Unitree DDS 固定 domain 1；测试/验收脚本要求系统内无其它
  `unitree_mujoco`；多实例/并行测试未支持。pytest 默认 ROS domain 43，验收脚本用 42。
- [ ] **默认只构建 9 包**：`scripts/build.sh` 构建 control_input_msgs、controller_common、
  go2_description、hardware_unitree_sdk2、keyboard_input、quadruped_bringup、rl_inference、
  rl_quadruped_controller、unitree_guide_controller；仓库根直接 `colcon build` 仍会因
  缺少 OCS2/Gazebo 依赖失败。需要 colcon preset 或按仿真器拆 workspace。
- [ ] **平台覆盖窄**：只在 x86_64 WSL2 + WSLg + 本机 GPU 工作；ARM64、原生 Ubuntu、
  Docker、不同 WSLg/GPU 驱动均未验证。
- [ ] **rosdep 不完整**：两个 Conan 包不是 rosdep key；完整仓库 `rosdep install` 仍不可用；
  依赖由 setup_env.sh 管理。
- [ ] **验收证据为时间点快照**：日志含 2026-12-26 的 PID/时间与 Conan cache 路径；
  代码变化后需重跑并更新 `docs/validation/v0.0.2/`（当前无自动报告/波形生成）。

## 6. 机型、控制器与真实部署

- [ ] OCS2 控制器：依赖、构建、模型推理未安装/未验收（RL 已在 v0.0.3 构建并以 Torch/himloco 验证观测/推理链路；策略质量/稳定性未验收）。
- [ ] Gazebo Classic/Harmonic、Isaac Sim：仅保留可选包，未构建/验证。
- [ ] Go1、A1、Aliengo、B2、Lite3、X30、Cyberdog、MagicDog、ANYmal C 描述包未接入
  MuJoCo 验证；xacro、参数与站立目标需逐台适配。
- [ ] 真实 Go2：网络/domain 切换、安全保护、急停、现场操作未验证；当前只建议仿真。
- [ ] 通用验证脚本：pytest/verify 的姿态、键位、阈值、FSM 日志检查为 Go2 专用，
  不能直接用于新机型。

## 7. 文档与版本管理

- [ ] **子包 README 尚未统一**：多处仍按上游 `~/ros2_ws`、Jazzy、Gazebo 命令描述；
  根 README、tests/README.md 与 conan/README.md 已更新到 v0.0.3（部分子包 README 仍为上游 v0.0.2 描述）。
- [ ] **没有正式 release/tag/changelog**：v0.0.2 目前为分支提交（用户将自行合并）；
  未打 tag / 生成 GitHub Release；`version.txt` 是简要版本状态。
- [ ] **硬件接口/控制器单元测试**：所有 C++ 逻辑仍靠 MuJoCo E2E 间接验证，未拆出
  gtest 单元测试与 mock 接口测试。
