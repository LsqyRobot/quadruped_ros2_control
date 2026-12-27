# v0.0.6 验证记录 — 3 状态 FSM + StandUp Action（无 FIXEDSTAND）

- 日期：2026-12-27（Asia/Shanghai）
- 分支：`v0.0.6`（基于已合并的 `main@5513e48` = v0.0.5）
- 环境：WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0 + unitree_mujoco（WSLg）
  + `rl_quadruped_controller`（默认 ONNX backend）
- 当前状态机与图：[docs/state_machine/README.md](../../state_machine/README.md)
- 与 v0.0.5 的差异：**FIXEDSTAND 已从 RL 控制器删除**；`RL` 改为复合状态（内部
  `stand_up → locomotion` phase）；模型站立通过 **StandUp Action** 调用；rqt 页改为 Action 版。
  旧 v0.0.5 记录（4 状态、旧一键宏、旧视频）为历史，见
  [docs/validation/v0.0.5/README.md](../v0.0.5/README.md)。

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

## 已知问题 / 边界（v0.0.6）

- **Action 无超时/重试**：`auto_stand_to_rl:false` 或门限长期不满足时，goal 一直处于
  stand_up；无自动失败/重试/诊断。手动 cancel 或 command 1/2 可退出。
- **stand_up phase 最短 1.8 s 硬编码**；门限/时间未按其他策略/地面调参。
- **`stand` 槽是必需项**：其他机器人旧配置（无 stand 槽）下 Action server 不启动、自动
  摔倒恢复不可用、RL 不可达；未做兼容 fallback。
- **command 语义变化**：command 3 不再使用；FIXEDDOWN command 2 不再去站立；旧 `2→2→3`
  脚本需要改用 StandUp Action。
- **摔倒检测**：仍然仅 IMU gravity+时间；只在 RL locomotion、command≠1/2 时；无高度/接触；
  跳跃/爬楼可能误触；真实摔倒/任意倾倒/楼梯/高台未系统验收；stand_up 失败无重试上限；
  无恢复统计/看门狗/急停。
- **rqt**：速度锁存无 deadman/看门狗；无连续摇杆；topic/namespace 写死；controller 停止后
  状态可能过期；无自动化 GUI 测试；部分按钮未逐项点测。
- `FIXEDDOWN` 仍是旧 PD（`down` 未配置）；其 1.8 s dwell 保留，StandUp Action 也会等它。
- 完整清单：[todo.md](../../../todo.md) 的「已知问题 / 风险记录：v0.0.6」；
  详细状态机/门限/时序：[docs/state_machine/README.md](../../state_machine/README.md)。
