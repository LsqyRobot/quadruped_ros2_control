# Go2 RL 控制器状态机（v0.0.6）

> 适用对象：`rl_quadruped_controller`（`LeggedGymController`），当前版本 **v0.0.6**。
>
> **FSM 只有 3 个状态：`PASSIVE` / `FIXEDDOWN` / `RL`；RL 控制器没有 `FIXEDSTAND`。**
> RL 包不存在 `StateFixedStand.{h,cpp}`；`FSMStateName::FIXEDSTAND` 只属于独立 guide 控制器。
> 模型站立（stand_up）是 **`RL` 状态内部的 `stand_up` phase**，通过 **ROS2 Action**
> `/rl_quadruped_controller/stand_up` 或摔倒恢复进入；站立稳定后自动切到 `RL` 的
> `locomotion` phase（主运动模型，当前配置为 walk_natural，之后更换主模型只改 policy 槽）。
> 独立 guide 控制器 FSM 与 OCS2 不在本文范围。
>
> 图是 Excalidraw 风格的可编辑图（`.excalidraw` 源 + PNG），图源与重绘方法见
> [§10](#10-流程图怎么画--怎么改)。

主要代码：

- `controllers/rl_quadruped_controller/src/RlQuadrupedController.cpp` — 3 状态调度、StandUp Action、摔倒恢复
- `controllers/rl_quadruped_controller/src/FSM/StateRL.cpp` — RL 复合状态：`stand_up` ↔ `locomotion` 内部 phase
- `controllers/rl_quadruped_controller/src/FSM/PolicyState.cpp` — 策略 runner、stand_up stability gate
- `controllers/rl_quadruped_controller/include/rl_quadruped_controller/FSM/PolicyTransition.h` — command 映射
- `commands/control_input_msgs/action/StandUp.action` — Action 接口
- `commands/rqt_rl_fsm_control/` — 无手柄 rqt 页面

---

## 0. 一眼看懂

```text
                         StandUp Action（/rl_quadruped_controller/stand_up）
                         ┌──────────────────────────────────────────────┐
                         │ 由当前状态决定路线：                          │
                         │  PASSIVE（未在阻尼）→ FIXEDDOWN → dwell →     │
                         │      RL stand_up                              │
                         │  PASSIVE（摔倒阻尼中）→ 接续阻尼 → RL stand_up │
                         │  FIXEDDOWN → 等 1.8 s dwell → RL stand_up     │
                         │  RL locomotion → PASSIVE 阻尼 0.6 s →        │
                         │      RL stand_up                              │
                         └──────────────────────────────────────────────┘
                                            │
   PASSIVE --command 2--> FIXEDDOWN          ▼
      ▲                       │        RL（内部 phase：stand_up → locomotion）
      │  command 1 / 摔倒      │            ▲                         │
      └───────────────────────┴────────────┘                         ▼
                                              稳定后自动切主运动模型（slot `rl`，现为 walk_natural）
```

- **启动默认在 `PASSIVE`**（阻尼，kp=0、kd=1），不会自动站起；`command 2` → `FIXEDDOWN`。
- **站立不是 FSM 状态**：调用 StandUp Action；控制器在 `RL` 内先跑 `stand_up`（policy 槽 `stand`），
  稳定后自动进入 `locomotion`（policy 槽 `rl`，主运动模型；当前 walk_natural）。
- **摔倒恢复**：`RL locomotion` 检测到摔倒 → `PASSIVE` 阻尼 0.6 s → `RL stand_up` →
  稳定后自动 `RL locomotion`。全程没有 `FIXEDSTAND`。
- **command 只剩 1/2 两个有效状态切换**（`3` 不再用于进入 RL，见 §2）。
- `FIXEDDOWN` 仍保留 1.8 s dwell；`RL stand_up` phase 也有 1.8 s 最短阶段时间 + 稳定门限
  （不是 FSM dwell）。`PASSIVE` 与 `RL locomotion` 无 dwell。

---

## 1. 总览图

![Go2 RL FSM overview (v0.0.6)](diagrams/go2_rl_fsm_overview.png)

- 图源：[diagrams/go2_rl_fsm_overview.excalidraw](diagrams/go2_rl_fsm_overview.excalidraw)
- 状态只有 3 个：`PASSIVE`、`FIXEDDOWN`、`RL`；`stand_up` / `locomotion` 是 `RL` 的内部 phase。
- 实线 = command 手动触发；绿色 = stand_up 稳定后的自动交接（phase 内，不是 FSM 转移）；
  红色虚线 = 摔倒检测 / 自动恢复。
- 未画的自环：`PASSIVE` 下 `command 0/1/3` 保持 PASSIVE；`FIXEDDOWN` 下 `command 0/2/3` 保持
  FIXEDDOWN；`RL` 下 `command 0/3` 保持 RL。

---

## 2. FSM 状态与 command 映射

### 2.1 状态总表

| 状态（`fsm_state` 字符串） | 默认实现 | 进入时 / 运行 | 离开条件 |
|---|---|---|---|
| **PASSIVE**（`passive`） | `StatePassive` | 所有 torque=0、position=0、velocity=0；**kp=0、kd=1**；`command=0` | `command 2` → `FIXEDDOWN`；`0/1/3` → 保持；无 dwell |
| **FIXEDDOWN**（`fixed down`） | 默认旧 PD `StateFixedDown`（没有 `down` 槽）；若配置 `down` 槽则 `PolicyState(DOWN)` | 旧 PD：记录 `q_start`、`command=0`、kp=80 / kd=3.5；`tanh(percent)` 1.2 s 插值到 `down_pos`；约 1.8 s 后才接受切换。没有 `command 2 → 站立` | dwell 后：`command 1` → `PASSIVE`；`0/2/3` → 保持 FIXEDDOWN；**不再去 FIXEDSTAND** |
| **RL**（`rl`）；内部 phase：`stand_up` / `locomotion` | `StateRL` 复合状态；`stand_up` 用 `stand` 槽（stand_up ONNX）；`locomotion` 用 `rl` 槽（walk_natural，可替换） | 见 §4；`fsm_state` 始终是 `rl`，phase 看 `rl_phase` | `command 1` → PASSIVE；`command 2` → FIXEDDOWN；其它 command 保持 RL；无 dwell |

- `FIXEDDOWN` 的旧 PD 仍保留 `1.2 s tanh 插值 + 1.8 s dwell`（`StateFixedDown`；
  `state_age_ticks_` 也按 1.8 s 用于 StandUp Action 的等待）。
- `FIXEDDOWN` 配置 `down` 槽时走 `PolicyState(DOWN)`：dwell 后同样只认 `command 1 → PASSIVE`，
  其它 command 保持 FIXEDDOWN（`PolicyTransition::DOWN` 已没有 FIXEDSTAND 目标）。
- **RL 是复合状态**：内部有两个 `PolicyState` runner，没有对应的 FSM 状态切换：
  - `stand_up` phase：`stand` 槽；进入时清空 command 与整条 body twist（vx/vy/vz/roll/pitch/rz）；跑 stand_up 模型；
  - `locomotion` phase：`rl` 槽（主运动模型）；进入时从零速度开始；接受统一 twist 的 `vx/vy/rz`；
  - `StateRL::checkChange()` 对两个 phase 都用 RL 的 command 映射。
- **主运动模型可替换**：stand_up 稳定后自动切到 `policy_models.rl.folder` 指向的模型
  （现在 `walk_natural`）。以后把 `rl` 槽换成别的模型/文件夹即可，FSM 不新增状态；`stand` 槽仍是
  `stand_up`。`rl_phase` 只表示 `stand_up` / `locomotion`，不表示具体模型名。
- **没有 FIXEDSTAND**：`FSMStateName::FIXEDSTAND` 只在共享 enum 里给 guide 控制器使用；
  RL controller 不构造、不映射、不发布 `fixed stand`；没有 `StateFixedStand`、
  `PolicyTransition::STAND`、command 3→RL 路径。

### 2.2 command → next 状态表

| 当前状态 | dwell | `command 1` | `command 2` | `command 3` | 其它（0 等） | 自动转移 |
|---|---:|---|---|---|---|---|
| `PASSIVE` | 无 | `PASSIVE` | **`FIXEDDOWN`** | `PASSIVE` | `PASSIVE` | 无（fall pending 时的阻尼计时见 §5） |
| `FIXEDDOWN` | **1.8 s** | `PASSIVE` | `FIXEDDOWN` | `FIXEDDOWN` | `FIXEDDOWN` | 无（StandUp Action 等完 dwell 后进入 RL stand_up） |
| `RL`（两个 phase） | 无 | **`PASSIVE`** | **`FIXEDDOWN`** | `RL` | `RL` | stand_up gate 满足 → RL locomotion（phase 内）；RL locomotion 摔倒 → PASSIVE（见 §5） |

> `command 3` 在所有状态都不触发切换。进入 RL 只能由 StandUp Action（站立稳定后自动）或
> 摔倒恢复自动路径；`PASSIVE` / `FIXEDDOWN` 不通过 command 2 站立。`2 → 2 → 3` 流程不适用，
> 请改用 `2` + StandUp Action。

命令语义：

- `/control_input` 的最后一条值锁存；`StatePassive::enter`、`StateFixedDown::enter` 会把
  `command` 清 0；进入 RL 时 controller/StateRL 会在开始 stand_up 前**清 command 与
  整条 twist（vx/vy/vz/roll/pitch/rz）**（防止旧的行走速度在站立后立即生效）。
- **操作员 command 1/2 优先于正在进行的 StandUp Action**：会 abort Action 并走手动切换
  （`1 → PASSIVE`；在 RL/PASSIVE 下 `2 → FIXEDDOWN`）。`command 3/0` 不改变状态。
- 取消 StandUp Action（action cancel）会回到 `PASSIVE` 阻尼，并 abort 该 goal。
- `FIXEDDOWN` 的 dwell 内，直接发 `command 1` 仍要等 dwell 结束（除非 action 被取消/override 路径）；
  StandUp Action 自己会按 `state_age_ticks_ >= 1.8 s × 500 Hz` 等完 dwell 再调 stand_up。

---

## 3. StandUp Action：用 Action 调用模型站立

接口定义：[`commands/control_input_msgs/action/StandUp.action`](../../commands/control_input_msgs/action/StandUp.action)

```text
action: /rl_quadruped_controller/stand_up
type:   control_input_msgs/action/StandUp
Goal:   （空；控制器根据当前 FSM 状态决定路径）
Feedback: string phase        # waiting_down | damping | stand_up
          string fsm_state    # passive | fixed down | rl
          float64 elapsed_sec  # 从 goal 被处理起
          float32 projected_gravity_z
          float32 joint_error
Result:  bool success
         string message
Cancel:  支持；取消后 controller 回 PASSIVE 阻尼，result 为 canceled / success=false
```

命令行直接调用（等 stand_up 稳定，可选择 --feedback 看阶段）：

```bash
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
ros2 topic echo /rl_quadruped_controller/rl_phase std_msgs/msg/String --once
```

- 服务端由 `rl_quadruped_controller` 在 `on_activate` 创建，只有在配置了 `policy_models.stand`
  （默认 `stand_up`）时启动；`on_deactivate` 会 abort 进行中的 goal。
- 同时只接受一个 goal；已有 goal 时新 goal 在 goal response 阶段被 **REJECT**。
- Feedback 约 10 Hz；`stand_up` phase 的 `projected_gravity_z` / `joint_error` 来自
  stand_up 模型的实时门限计算。
- **成功条件**：`stand_up` phase 达到最短阶段时间 + 稳定门限后，`StateRL` 已自动切到
  `locomotion`（主运动模型活跃）；result `success=true`，`message="stand_up stable; main motion
  model (slot 'rl') active"`。
- 若正在 stand_up 时又收到 goal：goal 被 REJECT（如果正处在自动摔倒恢复的 stand_up phase，
  没有 action goal；新 goal 会被接受后在 update 中 abort："stand_up is already in progress"）。

### 3.1 Goal 按当前状态选择的路径

| 收到 goal 时的状态 | 行为 | feedback 阶段（约） |
|---|---|---|
| `PASSIVE`，**没有** fall pending | **安全路线**：先 `command 2` 的逻辑等价地进入 `FIXEDDOWN`（旧 PD 趴下），等 **1.8 s dwell**，再进 `RL stand_up`；避免对仍站立的机器人直接跑 getup 模型 | `waiting_down` → `stand_up` |
| `PASSIVE`，**有** fall pending（摔倒阻尼倒计时中） | 加入现有 damping 倒计时；阻尼满 0.6 s 后进 `RL stand_up` | `damping` → `stand_up` |
| `FIXEDDOWN` | 等 `FIXEDDOWN` 的 1.8 s dwell（若已过则立即）→ `RL stand_up` | `waiting_down` → `stand_up` |
| `RL` · `locomotion` | 先 `RL locomotion → PASSIVE` 阻尼 0.6 s（`fall_recovery.damping_seconds`）→ `RL stand_up` | `damping` → `stand_up` |
| `RL` · `stand_up` | 已在站立中：goal 被拒绝/abort（不会并行跑第二个） | — |

- 为什么 `PASSIVE` 默认要先趴下：启动时的 `PASSIVE` 机器人可能还站着，stand_up 模型是从跌倒/
  趴下姿态训练的；直接对站立机器人跑 getup 会把它带倒。旧流程里用户先 `command 2 → FIXEDDOWN`
  再站；现在 Action 自动把这条安全路线做了（实测从 PASSIVE 调用：`PASSIVE → FIXEDDOWN
  (1.8 s dwell) → RL stand_up (1.8 s) → locomotion`，约 3.7 s）。
- 摔倒自动恢复走的是独立路径（不创建 Action goal），见 §5；它一定先经过 PASSIVE 阻尼 0.6 s
  再进 stand_up，不需要用户先按趴下。

### 3.2 stand_up → locomotion 的自动交接门限

`stand_up/config.yaml`（`config/onnx/stand_up/config.yaml` / pytorch 同值）：

```yaml
auto_stand_to_rl: true
stand_complete_gravity_z: -0.90
stand_complete_joint_error: 0.35
stand_complete_hold_seconds: 0.30
```

每个 500 Hz tick（从进入 `RL stand_up` 立刻开始）：

- `gravity[2]`：IMU 四元数把 `(0,0,-1)` 旋转到机体系；直立约 `−1.0`；
- `mean(|q_i − default_pos_i|)`：12 关节相对 stand_up 默认姿态的平均绝对误差；
- 条件 `gravity[2] ≤ −0.90` **且** `mean error ≤ 0.35 rad`，连续保持
  `stand_complete_hold_seconds`（0.30 s ≈ 150 ticks）→ `gate` 满足；
- 还要 `dwell_ticks ≥ min_dwell_ticks`：stand_up phase 的**最短阶段时间 1.8 s（≈900 ticks）**，
  防止在起立刚开始、关节快速经过默认姿态时就过早交给 walk_natural；
- 两者都满足时 `StateRL::run()` 在**同一 tick**执行 `stand_up_->exit()` → `locomotion_->enter()`
  （无 FSM 状态切换）并开始运行主运动模型；随后 Action goal 以 success 结束，`rl_phase`
  发布 `locomotion`。
- `auto_stand_to_rl` 为 false（或 manifest 无该值）时 `gate.enabled=false`，不会自动交接；
  Action 会一直处于 stand_up（无超时）；当前默认 true。
- command 1/2 可在 stand_up 期间直接离开 RL（手动覆盖，Action 被 abort）。

---

## 4. 进入 `RL stand_up` 的完整流程

### 4.1 StandUp Action（手动/外部调用）——流程图

![StandUp action entry flow](diagrams/go2_rl_standup_entry.png)

- 图源：[diagrams/go2_rl_standup_entry.excalidraw](diagrams/go2_rl_standup_entry.excalidraw)
- 对应实现：`RlQuadrupedController::update()` 的 StandUp action 块（`standup_stage_` =
  `WAITING_DOWN / DAMPING / STAND_UP`）。
- 路径汇总：
  1. `PASSIVE`（无 pending）→ `FIXEDDOWN` → 1.8 s dwell → `RL stand_up`；
  2. `PASSIVE`（pending）→ 继续阻尼至 0.6 s → `RL stand_up`；
  3. `FIXEDDOWN` → 等剩余 dwell（1.8 s）→ `RL stand_up`；
  4. `RL locomotion` → `PASSIVE` 阻尼 0.6 s → `RL stand_up`。
- 取消/覆盖：action cancel → 回 `PASSIVE`；`command 1` → `PASSIVE` 并 abort；`command 2`
  （在 RL/PASSIVE 时）→ `FIXEDDOWN` 并 abort。`command 3/0` 不改变状态。
- 如果启动时机器人仍在 `PASSIVE` 站立：Action 先做 `FIXEDDOWN` 再站立，不会对站姿直接跑 getup。

### 4.2 `RL stand_up → RL locomotion`（phase 内自动）

```text
RL stand_up（policy slot `stand` = stand_up）
   │  最短 1.8 s；同时 gz ≤ −0.90 且 mean|q−q_default| ≤ 0.35 连续 0.30 s
   │  （auto_stand_to_rl: true）
   ▼  （无 FSM 状态变化；rl_phase: stand_up → locomotion）
RL locomotion（policy slot `rl` = 主运动模型，当前 walk_natural；零速度起步）
```

之后 `rl_phase = locomotion`；Action goal 以 success 结束。

---

## 5. 摔倒检测 → 阻尼 → stand_up（自动恢复，不经过 Action）

只在 **RL locomotion** 中做自动摔倒检测：

```yaml
fall_recovery:
  enabled: true
  gravity_z_threshold: -0.5   # projected gravity z > 此值视为倒（直立=-1）
  hold_seconds: 0.4           # 连续满足时间（≈200 ticks）
  damping_seconds: 0.6        # PASSIVE 阻尼多久后进入 RL stand_up
```

判定：

1. `fall_recovery.enabled` 且 state 为 `RL`、phase 为 `locomotion`（stand_up 中不检测）；
2. 没有进行中的 StandUp action goal / 没有 pending damping；
3. `command != 1 && command != 2`（手动命令优先）；
4. `projected_gravity_z > −0.5`（`1 − 2(w²+z²)`；约倾斜 >60°）**连续** `0.4 s`。

触发后：

```text
RL locomotion
  │  WARN Fall detected → 清 twist（vx/vy/vz/roll/pitch/rz）、command=0
  ▼
PASSIVE 阻尼（kp=0、kd=1；pending=true、damping_ticks 从 0 计）
  │  0.6 s（≈300 ticks），期间 command 1/2 会取消 pending 回到手动
  ▼
RL stand_up（slot `stand`；最短 1.8 s + 门限 0.3 s）
  │  gate 满足 → phase 自动切换
  ▼
RL locomotion（slot `rl`；主运动模型）
```

- 手动 `command 1` 进入的 PASSIVE **没有** pending，不会自动站起；自动恢复只由摔倒检测或
  PASSIVE pending 触发。
- `FIXEDDOWN` / `RL stand_up` 中没有摔倒检测；stand_up 若一直不能稳定，没有失败超时/重试。
- 自动摔倒恢复与 StandUp Action 共用同一段 `stand_up → locomotion` 逻辑与门限，但不创建
  Action goal、不上报 Action result；用 `fsm_state` / `rl_phase` / 日志观察。
- 自动恢复期间如果用户调用 StandUp Action：若还在 PASSIVE pending，会加入阻尼倒计时；
  若已在 stand_up，则 goal 会被 abort（already in progress）。

---

## 6. 时序实例（v0.0.6 实测）

**StandUp Action（从 FIXEDDOWN，dwell 已过）**：

```text
Passive → command 2 → fixed down
wait 1.8 s dwell
StandUp action goal (accepted)
  → "StandUp action: FIXEDDOWN dwell complete -> start stand_up in RL phase"
  → Switched from fixed down to rl
  → RL phase -> stand_up
  → 1.8 s stand_up（gate 满足，实测 joint_error≈0.09 rad，gz≈−1.0）
  → RL phase stand_up -> locomotion
  → StandUp action succeeded（result.success=true）
  → forward vx=0.5: 500 Hz updates / 50 Hz inference / 300 runs; backend=onnx
```

**StandUp Action（从启动 PASSIVE）**：

```text
StandUp action goal
  → PASSIVE -> FIXEDDOWN first（安全路线）
  → 1.8 s dwell → Switched from fixed down to rl → RL stand_up
  → 1.8 s → RL locomotion；action success
（约 3.7 s；feedback: waiting_down → stand_up）
```

**StandUp Action（从 RL locomotion）**：

```text
StandUp action goal
  → RL locomotion -> PASSIVE damping (0.60 s) → RL stand_up
  → 1.8 s → RL locomotion；action success
```

**取消**：`cancel_goal_async()` → `StandUp action canceled` → `PASSIVE`；
`fsm_state=passive`，phase 置空；状态机不会卡在 stand_up。

**自动摔倒恢复**（强制阈值 −1.5 的测试；以及一次真实跌倒观察）：

```text
RL locomotion → Fall detected → Switched rl→passive → 0.6 s
→ PASSIVE damping complete → Switched passive→rl → RL stand_up
→ 1.8 s → RL locomotion …（循环可重复）
```

---

## 7. 参数与时间（500 Hz）

| 参数 / 项 | 默认 | 位置 | 说明 |
|---|---:|---|---|
| controller `update_rate` | 500 Hz | `robot_control.yaml` | 主 tick |
| 观测率 / 推理率 / 队列 | 500 Hz / 50 Hz / 100 | `rl_quadruped_controller.ros__parameters` | `stand_up` 与 `locomotion` 两个 runner 共用；进入各自 phase 时重置 |
| `FIXEDDOWN` dwell | 1.8 s（≈900 ticks） | 代码 `StateFixedDown`（percent<1.5，1.2 s 插值）；`down_dwell_ticks_` 同 1.8 s | 旧 PD / DOWN 槽；StandUp Action 在 FIXEDDOWN 也等它 |
| stand_up phase 最短时间 | **1.8 s**（≈900 ticks） | `PolicyState` `min_dwell_ticks_`（`transition != RL`） | 不是 FSM dwell；gate 必须同时满足 |
| `stand_complete_gravity_z` | `−0.90` | `config/onnx/stand_up/config.yaml`（pytorch 同值） | `gravity[2] ≤ 此值` |
| `stand_complete_joint_error` | `0.35 rad` | 同上 | 12 关节平均绝对误差上限 |
| `stand_complete_hold_seconds` | `0.30 s`（≈150 ticks） | 同上 | 门限连续保持时间；从进入 stand_up 开始累计 |
| `auto_stand_to_rl` | `true` | 同上 | false 时不会自动从 stand_up 切 locomotion（Action 无超时，会等待） |
| `fall_recovery.enabled` | `true` | `robot_control.yaml` | 关闭自动摔倒检测；手动 StandUp Action 仍可用 |
| `fall_recovery.gravity_z_threshold` | `−0.50` | 同上 | `projected_gz > 此值` 视为倒（约 >60°） |
| `fall_recovery.hold_seconds` | `0.4 s`（≈200 ticks） | 同上 | 连续满足才触发 |
| `fall_recovery.damping_seconds` | `0.6 s`（≈300 ticks） | 同上 | PASSIVE 阻尼时间；也是 RL locomotion 手动 StandUp 前的阻尼时间 |
| 默认 policy 槽 | `rl=walk_natural`、`stand=stand_up`；`down` 未配置 | `robot_control.yaml` → `policy_models` | `rl`=主运动模型（可替换）；`stand`=stand_up；`down` 可选模型，缺省旧 PD |
| `stand_kp` / `stand_kd`（旧 PD） | 80 / 3.5 | 代码默认（YAML 可覆盖） | 仅 FIXEDDOWN 旧 PD 使用；stand_up 模型自带 kp/kd |
| Max velocity in rqt | 0.60/0.40/0.60 | rqt 页面 | 只是 UI 默认范围，不是控制器限制 |

- 所有门限/时长都按 500 Hz tick 取整（`std::lround(seconds × frequency)`）。
- **时间源（v0.0.10）**：这些“500 Hz tick”是 controller update tick——`use_sim_time=true`
  （Webots launch 默认；`Ros2Supervisor` 发 `/clock`）时跑在仿真时间上，`use_sim_time=false`
  （MuJoCo 默认）时跑在墙钟上。因此 dwell / gate / fall recovery 的 tick 计数随所选时间源；
  `PolicyState` 的 50 Hz 观测采样改由 controller 时间戳驱动（不再有墙钟 sampler 线程），
  StandUp feedback 间隔/`elapsed_sec` 也使用 controller 时间（`rclcpp::Time`）。PS5 node 的
  UDP 超时、smoke/probe 的等待窗口仍墙钟。详见 [../webots.md](../webots.md) 的“时间源”与
  [AGENTS.md](../../AGENTS.md) §4。
- 观测、命令锁存、无运行时模型热切换等性质不变；主模型替换只在初始化时按
  `policy_models.rl` 读取。

---

## 8. `fsm_state` / `rl_phase` 与 rqt 页面

- `fsm_state`：`/rl_quadruped_controller/fsm_state`，`std_msgs/String`，值只有
  **`passive` / `fixed down` / `rl`**；on_activate、每次切换、5 Hz 刷新；`transient_local`。
- `rl_phase`：`/rl_quadruped_controller/rl_phase`，`std_msgs/String`；
  在 RL 时为 **`stand_up` / `locomotion`**，非 RL 为空字符串；同样切换+5 Hz、`transient_local`。
- StandUp Action feedback/result 也在 `/rl_quadruped_controller/stand_up` 上述。页面：
  `commands/rqt_rl_fsm_control`（`bash scripts/run_rqt_control.sh`）。

![rqt / StandUp Action 时序图](diagrams/go2_rl_standup_action.png)

- 图源：[diagrams/go2_rl_standup_action.excalidraw](diagrams/go2_rl_standup_action.excalidraw)
- 页面现在**没有“一键翻身站立”宏、没有“进入 RL”按钮**：顶部绿色按钮直接发
  **StandUp Action goal**；`阻尼 PASSIVE (command 1)`、`趴下 FIXEDDOWN (command 2)` 只发一条
  command；`停止移动 / 取消站立` 取消 action（controller 回 PASSIVE）并清零。
- 速度 `vx/vy/rz`（标准 body twist）只在 `RL · locomotion` 且无 action pending 时允许发送；RL stand_up 期间禁用。
- 实机测试（v0.0.6，MuJoCo）：从 PASSIVE 页面点击绿色 StandUp 按钮 →
  `PASSIVE → FIXEDDOWN → RL stand_up → RL locomotion`，action success，页面显示
  「RL · locomotion 主运动模型（walk_natural）」；点击 `阻尼` 后回到 PASSIVE；单独 action 的
  cancel 也测试过回 PASSIVE。rqt 实机截图见 `docs/validation/v0.0.6/rqt_standup_action.png`。

> 只测试了上述路径（含 action from FIXEDDOWN / PASSIVE / RL locomotion 与 cancel）；
> 无 `FIXEDSTAND`；`command` 的 dwell/override 边界与 rqt 速度按钮仍未逐项实机验证，见 §9。

### 8.1 随机摔倒姿态演示

![Go2 随机摔倒姿态 → StandUp Action 站起（contact sheet）](../validation/v0.0.6/go2_random_fall_standup_contact_sheet.jpg)

▶ [视频 MP4（15 s）](../validation/v0.0.6/go2_random_fall_standup_demo.mp4)
· [GIF 预览](../validation/v0.0.6/go2_random_fall_standup_preview.gif)
· [实测指标 JSON](../validation/v0.0.6/random_fall_standup_metrics.json)
· [完整验证记录 §6](../validation/v0.0.6/README.md)

- `scripts/tools/gen_fallen_pose_scene.py` 随机生成 3 个摔倒姿态（随机基座 roll/pitch/yaw、
  位置/高度、12 个关节角；seed `20261227 + 101·i`），`scripts/run_random_pose_demo.sh`
  逐个用 keyframe 载入 MuJoCo，并在控制器处于 `RL locomotion` 时调用 **同一个 StandUp
  Action**：`RL locomotion → PASSIVE 阻尼 0.6 s → RL stand_up → 自动 RL locomotion`。
- 结果：**3/3 成功**，Action 每次 **2.41 s**，交接时 `gz −0.99 ~ −1.00`、
  `mean|q−q0| 0.082–0.103 rad`；成功后保持 2.2 s 无复倒；**默认门限未放宽**（0.35）。
  另 8 个 near-down/default-tilt keyframe 样本（stand-alone）也全部成功；合计 11/11 有效样本。
  覆盖 roll −158°（仰翻）、−73°/−79°（侧翻）、+106°、−26°（近趴卧）等姿态。
- **不是物理推倒**：演示通过 keyframe 注入姿态（MuJoCo `Load key`），没有模拟随机外力/真实
  摔倒动力学；任意姿态、真实碰撞、楼梯/高台、真机仍未验收。完整边界见
  [v0.0.6 验证记录 §6.3](../validation/v0.0.6/README.md)。
- **MuJoCo 构造陷阱**：hinge 实际角度 = `qpos − ref`，qpos0 = `ref`；把角度写进 joint `ref`
  并不会改变物理初始角（实测仍在 0 位），且随机基座高度可能穿地导致弹飞。最终用 keyframe
  `qpos`（refs=0）+ `Load key` 生成/载入姿态；生成器不自动做穿地检查，换 seed 可用 `--lift`。
- 录制在 Windows 端抓 MuJoCo 窗口帧（WSLg 下 OpenGL x11grab 为黑屏）；`Load key` 用
  `xdotool` 点击窗口相对坐标 (75, 540)——都是演示工具细节，不是产品接口。

---

## 9. 边界与已知问题（先看这里）

- **RL 没有 FIXEDSTAND**：RL controller 的 FSM 只有 PASSIVE / FIXEDDOWN / RL；没有
  `StateFixedStand` 文件；`command 3` 不进入 RL；`FIXEDDOWN` 的 `command 2` 不站立。
  `2 → 2 → 3` 流程不适用，请改用 StandUp Action。
- **Action 入口**：`PASSIVE` 无 pending 时 Action 会先做 `FIXEDDOWN` 再站（避免对站立机器人
  直接跑 getup）；所以“从启动 PASSIVE 一键站”约需 3.7 s；从 FIXEDDOWN 约 1.8 s；从 RL
  locomotion 约 0.6 + 1.8 s。
- **没有 Action 超时/重试**：`auto_stand_to_rl: false`、模型不收敛或持续门限不满足时，
  goal 会一直处于 stand_up；取消只能显式 cancel / command 1/2。需要后续加 timeout/failure
  诊断。
- **stand_up 最短 1.8 s 是硬编码**，不是模型 manifest 的可配字段；
  `auto_stand_to_rl`/`stand_complete_*` 仍来自 manifest。
- **摔倒检测**仍仅用 IMU projected gravity z + 0.4 s hold；无 base height/足端接触；只在 RL
  locomotion 生效；跳跃/爬楼/高台大姿态可能误触；阈值需按技能调。没有系统性真实摔倒验收
  （仅在一次错误从 PASSIVE 直接站立的测试中观察到真实 Sim 倒地和自动恢复循环；随后已改为
  PASSIVE→FIXEDDOWN 安全路径）。§8.1 的随机姿态演示是 keyframe 注入（3 个公开 + 8 个补充，
  11/11 成功），**不是**随机外力/真实摔倒动力学验收。
- **无 FIXEDSTAND 后的恢复边界**：stand_up 若失效无 fallback/重试上限；§8.1 已覆盖若干随机
  侧翻/仰翻 keyframe 姿态，但任意/极端姿态、真实碰撞与真机仍未验证；无恢复统计、急停、
  看门狗；`PASSIVE` / `FIXEDDOWN` 中摔倒不触发自动恢复。
- **兼容性**：`StateRL` 需要 `policy_models.stand`；没有 `stand` 槽的旧配置下 StandUp Action
  不启动、摔倒恢复不可用、RL 无法进入（仅保留代码路径）。其他机器人描述包的旧 RL 配置
  需要补 `stand` 槽或另行适配。
- **rqt**：只验证了 action success/PASSIVE/cancel 主路径；速度按钮、`趴下` 按钮、速度锁存
  无 deadman/看门狗、topic/namespace 写死、controller 停止后状态可能过期等问题仍在。
- 完整问题/风险清单见 [todo.md](../../todo.md)。

---

## 10. 流程图怎么画 / 怎么改

图是**可编辑 Excalidraw 场景**（不是 mermaid/截图）：

| 图 | PNG | Excalidraw 源 |
|---|---|---|
| FSM 总览（3 状态 + RL 两个 phase + Action/摔倒入口） | [go2_rl_fsm_overview.png](diagrams/go2_rl_fsm_overview.png) | [go2_rl_fsm_overview.excalidraw](diagrams/go2_rl_fsm_overview.excalidraw) |
| StandUp Action 按状态选择路径的流程图 | [go2_rl_standup_entry.png](diagrams/go2_rl_standup_entry.png) | [go2_rl_standup_entry.excalidraw](diagrams/go2_rl_standup_entry.excalidraw) |
| rqt 页面 / Action / 状态反馈时序 | [go2_rl_standup_action.png](diagrams/go2_rl_standup_action.png) | [go2_rl_standup_action.excalidraw](diagrams/go2_rl_standup_action.excalidraw) |

- 场景由标准库 Python 生成：[diagrams/build_diagrams.py](diagrams/build_diagrams.py)；
  用官方 **`@excalidraw/cli` v1.4.0**（本地 Chrome）渲染 PNG；Excalifont 手写体 +
  圆角 + 手绘 wiggle + pastel 配色。中文由系统 sans 字体回退（Excalifont 无 CJK）。
- 手工编辑：打开 <https://excalidraw.com/> → File → Open / 拖入 `.excalidraw`；
  卡片/文字/箭头/菱形都是原生元素；改完导出 PNG 覆盖同名文件（或命令行重渲染）。
- 重渲染（仓库根目录，需要 Python3 + node/pnpm + Chrome/Chromium/Edge/Firefox）：

  ```bash
  python3 docs/state_machine/diagrams/build_diagrams.py
  pnpm dlx @excalidraw/cli@1.4.0 render \
    docs/state_machine/diagrams/go2_rl_fsm_overview.excalidraw \
    --out docs/state_machine/diagrams/go2_rl_fsm_overview.png --scale 1.5
  # 同样处理 go2_rl_standup_entry / go2_rl_standup_action
  ```
  Windows 上发现不了 Chrome 时加 `--browser-path "C:\Program Files\Google\Chrome\Application\chrome.exe"`。

- 约定：蓝=PASSIVE（阻尼）、黄=FIXEDDOWN、绿/紫=RL；`stand_up` phase=紫蓝、`locomotion`=绿；
  绿色实线=自动交接，红色虚线=摔倒恢复，深色实线=command/Action。
- 改状态机时同步更新：`RlQuadrupedController.cpp` / `StateRL.cpp` / `PolicyTransition.h` /
  `robot_control.yaml` / `stand_up/config.yaml`、本文各表、`build_diagrams.py` 的图、
  重渲染 PNG，以及 `docs/validation/v0.0.6/README.md` 的实测记录。

---

## 附：关键文件速查

| 看什么 | 去哪里 |
|---|---|
| 3 状态调度、StandUp Action server、fall recovery、状态发布 | `controllers/rl_quadruped_controller/src/RlQuadrupedController.cpp` |
| RL 复合状态：stand_up → locomotion | `controllers/rl_quadruped_controller/include/rl_quadruped_controller/FSM/StateRL.h` + `src/FSM/StateRL.cpp` |
| command 映射（RL / DOWN / 内部 STAND_UP） | `controllers/rl_quadruped_controller/include/rl_quadruped_controller/FSM/PolicyTransition.h` |
| stand_up 门限、最短 1.8 s、dwell | `controllers/rl_quadruped_controller/src/FSM/PolicyState.cpp` |
| PASSIVE / FIXEDDOWN | `libraries/controller_common/src/FSM/StatePassive.cpp` / `StateFixedDown.cpp` |
| StandUp Action 定义 | `commands/control_input_msgs/action/StandUp.action` |
| stand_up 门限 / 默认姿态 | `descriptions/unitree/go2_description/config/onnx/stand_up/config.yaml` |
| rqt 页 | `commands/rqt_rl_fsm_control/rqt_rl_fsm_control/fsm_control.py` |
| v0.0.6 实测记录 | `docs/validation/v0.0.6/README.md` |
| `ros2_control` 接口合同 / controller_manager 如何加载 hardware / 非话题通信 | [hardwares/README.md](../../hardwares/README.md) |
| 未解决问题 | `todo.md` |
