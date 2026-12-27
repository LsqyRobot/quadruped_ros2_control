# v0.0.6 验证记录 — 3 状态 FSM + StandUp Action（无 FIXEDSTAND）

- 日期：2026-12-27（Asia/Shanghai）
- 分支：`v0.0.6`（基于已合并的 `main@5513e48` = v0.0.5）
- 环境：WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0 + unitree_mujoco（WSLg）
  + `rl_quadruped_controller`（默认 ONNX backend）
- 当前状态机与图：[docs/state_machine/README.md](../../state_machine/README.md)
- 与 v0.0.5 的差异：**FIXEDSTAND 已从 RL 控制器删除**；`RL` 改为复合状态（内部
  `stand_up → locomotion` phase）；模型站立通过 **StandUp Action** 调用；rqt 页改为 Action 版。
- 历史版本说明：旧 v0.0.1–v0.0.5 的验证目录（包括 v0.0.5 的 4 状态/旧一键宏/旧视频）已按
  用户要求移到 git 历史（完整内容见提交 `06b0906`；索引与取回方法见
  [docs/validation/README.md](../README.md)）。当前工作树只保留本 v0.0.6 记录。

## 变更内容

- FSM 只有 `PASSIVE` / `FIXEDDOWN` / `RL` 三个状态；删除 RL 包的 `StateFixedStand.{h,cpp}`、
  `PolicyTransition::STAND`、command 3→RL 路径、所有 FIXEDSTAND 转移与 `fixed stand` 状态字符串。
  `FIXEDDOWN` dwell 后只认 `command 1 → PASSIVE`（command 2 不再站立）；command 3 不再使用。
- `StateRL` 复合状态：phase `stand_up`（slot `stand` = stand_up ONNX）→ 稳定门限后自动 phase
  `locomotion`（slot `rl` = 主运动模型；当前 himloco；以后更换 `policy_models.rl.folder`
  即可换主模型，FSM 不变）。新增 `/rl_quadruped_controller/rl_phase`（`stand_up` /
  `locomotion`；切换+5 Hz，transient_local）。
- 新 Action：`control_input_msgs/action/StandUp`，action `/rl_quadruped_controller/stand_up`
  （空 Goal；feedback：`phase` wait/damping/stand_up + `fsm_state` + elapsed/gz/qerr；
  result：`success` + `message`；支持 cancel；约 10 Hz feedback）。
- `stand_up` phase 最短 1.8 s（`PolicyState`），并需要 gate：`gz ≤ −0.90` 且
  `mean|q−q0| ≤ 0.35 rad` 连续 0.30 s（`auto_stand_to_rl: true`）。
- 摔倒恢复：`RL locomotion` 检测到摔倒 → `PASSIVE` 阻尼 0.6 s → `RL stand_up` → 自动
  `RL locomotion`；没有 FIXEDSTAND、不创建 Action goal/result。
- rqt 页面：绿色「调用站立 StandUp Action」按钮；删除旧一键宏 / “进入 RL”按钮。

## 自动化检查

- **Build**：10 packages 成功（`scripts/build.sh`）
- **colcon**：44 tests / 0 failures；gtest 37 cases（model_manager 7、observation 6、
  policy_state **4**：新增 `StandUpIsInternalPhase` / `NoFixedStandTarget`、rl_inference 20）
- **静态 pytest**：17 passed（新增：无 `FSMStateName::FIXEDSTAND` / 无 StateFixedStand 文件 /
  StateRL.cpp / StandUp.action / `/rl_quadruped_controller/stand_up` / `rl_phase` / rqt
  ActionClient 契约）
- `test_policy_state` 断言 `PolicyTransition::STAND_UP` 不会产生 FIXEDSTAND 目标，
  且三 transition × command 0–5 都没有 FIXEDSTAND。

## 实测（MuJoCo + WSLg，默认 ONNX）

### 1) 默认 probe：StandUp Action from FIXEDDOWN

脚本：[`scripts/tools/rl_pipeline_probe.py`](../../../scripts/tools/rl_pipeline_probe.py)（已重写）

```text
passive → command 2 → fixed down → wait dwell
StandUp goal accepted (fsm_state='fixed down')
  → "StandUp action: FIXEDDOWN dwell complete -> start stand_up in RL phase"
  → Switched from fixed down to rl
  → RL phase -> stand_up (slot 'stand')       [1.8 s 最短 + gate]
  → Stand-up stable (gravity_z=-1.000, joint_error=0.092 rad):
      RL phase stand_up -> locomotion (main motion model slot 'rl')
  → StandUp action succeeded                  [result.success=true]
  → RL locomotion 前进 ly=0.15：
      updates=500.0 Hz, sampled=50.0 Hz, inference=50.0 Hz, backend=onnx, 300 runs
```

- **无** `fixed stand` / `Switched from fixed down to fixed stand` / `Switched from fixed stand to rl`。
- `configured slots: [rl=himloco, stand=stand_up]`；stand_up→locomotion 实测 **1.80 s**。
- probe 自身断言 `Switched from fixed down to fixed stand` 不存在。

### 2) StandUp Action from PASSIVE（启动安全路线）

启动 PASSIVE 时机器人可能仍站着，直接跑 getup 会把机器人带倒（本轮的早期实现观察到并修正）。
现在的 Action 从无 pending 的 PASSIVE 会先等价执行 `FIXEDDOWN`（安全趴下）→ 等 1.8 s dwell
→ `RL stand_up` → `RL locomotion`：

```text
StandUp action accepted (fsm_state='passive')
  → "PASSIVE -> FIXEDDOWN first (safe down pose), then stand_up after the 1.8 s dwell"
  → Switched from passive to fixed down
  → feedback: waiting_down …（1.8 s）→ stand_up (fsm_state=rl, 1.8 s)
  → RL phase stand_up -> locomotion；Action success
```

- 实测总耗时约 **3.7 s**（1.8 s dwell + 1.8 s stand_up + 反馈/状态开销）；成功，无 fixed stand。
- 同一路径从 rqt 页面绿色按钮点击也实测成功（见 §4）。

### 3) StandUp Action from RL locomotion / cancel

```text
StandUp action from RL locomotion:
  → "RL locomotion -> PASSIVE damping (0.60 s) before stand_up"
  → Switched rl → passive → 0.6 s → Switched passive → rl → RL stand_up
  → 1.8 s → RL locomotion；Action success
cancel：
  → "StandUp action canceled by client; returning to PASSIVE damping"
  → result canceled / success=false；state=passive，rl_phase 空
```

（测试脚本为一次性本地探测；controller 侧日志摘要见上；未作为自动化门禁入库。）

### 4) rqt Action 页面

![rqt StandUp Action 页面：RL locomotion（Action 成功）](rqt_standup_action.png)

- `scripts/run_rqt_control.sh` 打开新版页面；初始显示 PASSIVE，随后通过 xdotool 在页面
  点击绿色「调用站立 StandUp Action」：控制器走
  `PASSIVE → FIXEDDOWN → RL stand_up → RL locomotion`，Action success，页面状态条显示
  「RL · locomotion 主运动模型（himloco）」，日志显示 feedback / success；截图即此刻。
- 点击页面「阻尼 PASSIVE」后状态回到 passive；随后再次点击 Action 成功回到 RL locomotion。
- 未在页面上逐项点测：`趴下 FIXEDDOWN` 按钮、速度发送/停止按钮、页面「停止移动 / 取消站立」
  按钮（controller 侧 action cancel 已单独测过）。
- 未验证真实机器人桌面上的 rqt 插件发现/依赖。

### 5) 自动摔倒恢复（强制阈值）

临时把 `fall_recovery.gravity_z_threshold` 设为 `−1.5`（强制“永远判倒”），通过 StandUp
Action 起立并进入 locomotion 后：

```text
RL locomotion → Fall detected (gz=-1.000 > -1.500 for >= 0.40 s)
  → Switched rl → passive → 0.6 s → PASSIVE damping complete
  → Switched passive → rl → RL phase stand_up → 1.8 s → RL locomotion
  → Fall detected → …（循环重复，全部成功恢复）
```

- 无 FIXEDSTAND；自动恢复不经过 Action。
- 另一次在修正 PASSIVE 安全路线前，误从仍站立的 PASSIVE 直接触发 getup 导致机器人真实
  在 MuJoCo 中倒地，日志中出现真实 gravity（gz 从 −1 到 0.466 / 0.975 等）触发的
  `Fall detected → PASSIVE → RL stand_up → RL locomotion` 循环；该次是异常操作暴露的问题，
  不是受控的真实摔倒验收。随后已修复 PASSIVE 路线并重测通过。

## 6) 随机摔倒姿态 → StandUp Action 站起（v0.0.6 演示追加）

[![Go2 随机摔倒后由 StandUp Action 站起（GIF 预览）](go2_random_fall_standup_preview.gif)](go2_random_fall_standup_demo.mp4)

▶ [完整视频 MP4（15 s · 960×784 · 1.9 MB）](go2_random_fall_standup_demo.mp4)
· [分镜 contact sheet](go2_random_fall_standup_contact_sheet.jpg)
· [实测指标 JSON](random_fall_standup_metrics.json)

### 6.1 做了什么

- 用 `scripts/tools/gen_fallen_pose_scene.py` 随机生成 3 个 **MuJoCo 摔倒姿态**
  （uniform：基座 x/y/z、roll、pitch、yaw 与 12 个关节角全部随机；固定种子
  `20261227 + 101·i`，i=0,1,2 → 20261227 / 20261328 / 20261429）。种子可完全复现视频中的
  3 个姿势。
- 每个姿态由 `unitree_mujoco` 的 **keyframe 0（原 home key）** 表示；控制器先正常完成一次
  `FIXEDDOWN → StandUp → RL locomotion`，再把仿真场景换成随机姿态 scene，通过 MuJoCo GUI 的
  `Load key` 载入 key 0，**立即调用同一个 StandUp Action**
  （`/rl_quadruped_controller/stand_up`）；随后控制器走：
  `RL locomotion → PASSIVE 阻尼 0.6 s → RL stand_up → 自动 RL locomotion（主模型 himloco）`。
  FSM 状态始终是 `rl`，没有 FIXEDSTAND；**没有改门限**（默认 `gz ≤ −0.90`、
  `mean|q−q0| ≤ 0.35 rad` 持续 0.30 s + 最短 1.8 s stand_up phase）。
- 复现（WSLg + xdotool；一条命令生成 3 个场景、逐个起停完整控制栈并调用真实 Action）：

  ```bash
  bash scripts/run_random_pose_demo.sh
  # 可选：RANDOM_POSE_SEED=20261227 RANDOM_POSE_COUNT=3 ...
  ```

  产物：`build/fallen_pose_demo/pose_0X/{go2.xml,scene.xml,pose.json}` 与
  `build/random_pose_demo/pose_0X/{metrics.json,control.log,...}`。
- 视频/分镜由 Windows 端抓取 MuJoCo 窗口帧（约 12.4 fps）后用 ffmpeg 合成（WSLg 下
  MuJoCo OpenGL 的 x11grab 是黑屏；原始帧不入库）；录制用的 Windows 抓帧脚本为本地临时工具，
  未随仓库提交。

### 6.2 结果（public 3 clips in video）

| # | seed | roll / pitch / yaw (°) | Action 耗时 | 交接 gz | 交接 mean∥q−q0∥ | 成功后 2.2 s |
|---|---|---|---|---|---|---|
| 1 | 20261227 | −72.95 / −9.27 / +124.24 | 2.41 s | −0.998 | 0.103 rad | 0 次 Fall detected |
| 2 | 20261328 | −157.67 / +23.28 / +85.95 | 2.41 s | −0.996 | 0.089 rad | 0 次 Fall detected |
| 3 | 20261429 | +105.58 / +25.78 / −42.63 | 2.41 s | −0.999 | 0.082 rad | 0 次 Fall detected |

- **3/3 成功**（Action `status=4`、`success=true`、`message="stand_up stable; main motion
  model (slot 'rl') active"`）；每次 Action 从开始到 locomotion 2.41 s。
- 另外 8 个有效 keyframe 随机样本（near-down/default-tilt：`near_down_mild_101/103/106/107/
  110/111/104`、`default_tilt_44`）在同一默认门限下也全部恢复成功；合计 **11/11 个有效随机
  keyframe 样本成功**（补充样本没有进公开视频，仅在本地 stand-alone 运行验证）。
- 这些姿态覆盖：侧翻（roll −73°/−79°）、仰翻/近倒立（roll −158°）、另一侧翻（roll +106°）、
  近趴卧（roll −26°）等；每次 `stand_up` 结束后在 `rl_phase=locomotion` 保持 2.2 s，没有
  再次触发 `Fall detected`。
- 用仓库内脚本复跑（`bash scripts/run_random_pose_demo.sh`，默认 seed/count）亦 **3/3 成功**：
  Action 各 2.41 s；交接 gz −0.994 ~ −1.000、mean|q−q0| 0.091–0.104 rad；0 次 post-success
  Fall detected；产物在 `build/random_pose_demo/pose_0X/metrics.json`（`build/` 不入库）。

### 6.3 方法与限制（重要，别过度解读）

- **是 keyframe 注入，不是物理推倒**：视频在控制器处于 `RL locomotion` 时，把 MuJoCo 机器人
  状态跳到随机摔倒姿态（keyframe），再调用 StandUp Action；没有模拟随机外力/真实跌倒动力学。
  它证明 stand_up 模型 + Action 能从这些随机初始姿态站起，**不是**“任意摔倒都能救”的验收。
- **MuJoCo `ref` 的坑（给后续 agent）**：hinge 关节实际角度是 `qpos − ref`，qpos0 初始化为
  `ref`；把目标角度写进 joint `ref` 并不能设置物理初始角度（实际仍为 0）。第一版随机姿态曾
  因此让关节角没生效、基座穿地并弹飞，得到大量假失败；最终改为 **keyframe qpos**（保持
  `refs=0`）+ `Load key` 后才得到正确、可重复的结果。修改 demo 生成器时不要退回 `ref` 方案。
- 生成器现在不对任意种子自动做碰撞检查；文档中的 3 个 seed 已验证 keyframe 无穿地（用 MuJoCo
  contact check）。若更换 seed 后出现穿地/弹飞，用 `--lift` 抬高 keyframe 的 base z。
- `Load key` 通过 `xdotool` 在 WSLg MuJoCo 窗口相对坐标 (75, 540) 点击（窗口 client 1706×960）；
  换了 UI 缩放/窗口布局可能需要调整（`scripts/tools/random_pose_standup_demo.py`
  `LOAD_KEY_CLICK`）。这是 WSLg + xdotool 的演示脚本，不是产品接口。
- 脚本会 `pkill` 残留的 `unitree_mujoco` / `ros2_control_node`，使用独立
  `ROS_DOMAIN_ID=55`；不要与手动 rqt controller 同时运行。
- 仍 **没有验证**：真实推倒/真实物理摔倒、任意姿态（随机分布之外的极限姿态）、楼梯/高台/
  真机、失败重试/超时、更低/更高摩擦地面、主模型换成 himloco 以外模型时的 stand_up 交接。
- 早期因 `ref`/穿地产生的失败尝试不计入样本统计；上述 11 个样本是修正构造方法后的有效测试。

## 已知问题 / 边界（v0.0.6）

- **Action 无超时/重试**：`auto_stand_to_rl:false` 或门限长期不满足时，goal 一直处于
  stand_up；无自动失败/重试/诊断。手动 cancel 或 command 1/2 可退出。
- **stand_up phase 最短 1.8 s 硬编码**；门限/时间未按其他策略/地面调参。
- **`stand` 槽是必需项**：其他机器人旧配置（无 stand 槽）下 Action server 不启动、自动
  摔倒恢复不可用、RL 不可达；未做兼容 fallback。
- **command 语义变化**：command 3 不再使用；FIXEDDOWN command 2 不再去站立；旧 `2→2→3`
  脚本需要改用 StandUp Action。
- **摔倒检测**：仍然仅 IMU gravity+时间；只在 RL locomotion、command≠1/2 时；无高度/接触；
  跳跃/爬楼可能误触；stand_up 失败无重试上限；无恢复统计/看门狗/急停。
  v0.0.6 随机姿态演示（§6）证明 stand_up 可从 11 个 keyframe 随机样本站起，但**是姿态注入、
  不是真实摔倒动力学**；任意姿态/真实推倒/楼梯/高台/真机仍未系统验收。
- **随机姿态演示脚本的边界**：`gen_fallen_pose_scene.py` 不自动做穿地检查（可用 `--lift`）；
  `Load key` 依赖 WSLg MuJoCo 窗口相对坐标 + xdotool；demo 与手动 controller/rqt 不要同域
  同时运行（脚本会清理旧 sim/controller，使用 `ROS_DOMAIN_ID=55`）。
- **rqt**：速度锁存无 deadman/看门狗；无连续摇杆；topic/namespace 写死；controller 停止后
  状态可能过期；无自动化 GUI 测试；部分按钮未逐项点测。
- `FIXEDDOWN` 仍是旧 PD（`down` 未配置）；其 1.8 s dwell 保留，StandUp Action 也会等它。
- 完整清单：[todo.md](../../../todo.md) 的「已知问题 / 风险记录：v0.0.6」；
  详细状态机/门限/时序：[docs/state_machine/README.md](../../state_machine/README.md)。
