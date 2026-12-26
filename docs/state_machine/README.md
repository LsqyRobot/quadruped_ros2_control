# Go2 RL 控制器状态机（当前设定）

> 适用对象：`rl_quadruped_controller`（`LeggedGymController`），分支 **`v0.0.6`**
> （基于已合并的 `main@5513e48`，即 v0.0.5 之后）。
>
> 本文说的“当前状态机”是 **RL 控制器**的 4 状态 FSM：
> `PASSIVE ↔ FIXEDDOWN ↔ FIXEDSTAND ↔ RL`，外加 `stand_up` 自动交接与
> `RL → PASSIVE → stand_up` 的摔倒恢复。`unitree_guide_controller` 是另一套独立旧 FSM
> （`FIXEDSTAND / FREESTAND / TROTTING / ...`），不在本文范围；OCS2 是可选的未验证模块。
>
> 图是 **Excalidraw 风格**（手绘线条、圆角卡片、可编辑 `.excalidraw` 源文件），
> 不是 Mermaid 截图。图源与重绘方法见 [§10](#10-流程图怎么画--怎么改)。

相关代码：`controllers/rl_quadruped_controller/src/RlQuadrupedController.cpp`（FSM 调度与摔倒恢复）、
`controllers/rl_quadruped_controller/src/FSM/PolicyState.cpp`（dwell / 自动交接）、
`controllers/rl_quadruped_controller/include/rl_quadruped_controller/FSM/PolicyTransition.h`（command 映射）、
`libraries/controller_common/src/FSM/StatePassive.cpp` / `StateFixedDown.cpp`、
`commands/rqt_rl_fsm_control/`（无手柄 rqt 页）。
配置：`descriptions/unitree/go2_description/config/robot_control.yaml`。

---

## 0. 一眼看懂

- 启动后 FSM 默认在 **PASSIVE（阻尼）**；不会自动站起来。
- 正常翻身站立链路：

  ```text
  PASSIVE --command 2--> FIXEDDOWN --(保持 1.8 s；再发 command 2)--> FIXEDSTAND
      --stand_up 直立门限满足并保持 0.3 s--> RL (himloco)
  ```

- `FIXEDSTAND` 默认跑 **stand_up ONNX** 模型（翻身站立）；`RL` 默认跑 **himloco ONNX**。
- `FIXEDDOWN` 目前没有训练模型，仍是旧 PD（`down` 槽未配置）。
- **摔倒自动恢复**（默认开启）：`RL` 中检测到 `projected gz > −0.5` 连续 0.4 s
  → 自动进 **PASSIVE 阻尼** 0.6 s → 自动进 **FIXEDSTAND** 调用 `stand_up`
  → 直立门限满足后自动回 `RL`。
- `command 1/2` 在 `RL` 中随时可手动退出；`PASSIVE` 的 `command 2` 进 `FIXEDDOWN`。
- `FIXEDDOWN` / `FIXEDSTAND` 进入后 **1.8 s（dwell）内不响应 command 切换**；
  `PASSIVE` 与 `RL` 没有 dwell。
- 命令输入是 **latched**（`/control_input` 最后一条消息会被 controller 保持），
  且进入 `PASSIVE` / `FIXEDDOWN` 会**清 command=0**；进入 `FIXEDSTAND` **不会**自动清 0。
  这两点直接影响手动操作，详见 [§5](#5-command-清-0先记牢) 与 [§8](#8-无手柄-rqt-页怎么驱动状态机)。

---

## 1. 总览图（主流程 + 自动路径 + 命令回退）

![Go2 RL FSM overview](diagrams/go2_rl_fsm_overview.png)

- 图源：[diagrams/go2_rl_fsm_overview.excalidraw](diagrams/go2_rl_fsm_overview.excalidraw)
- 实线 = command 手动触发；绿色 = `stand_up` 自动交接；红色虚线 = 摔倒检测 / 阻尼恢复。
- 图把最重要的 command 回退路径都画了；**所有 command 的完整映射见 §3 表**。
- 未画的自环：`RL` 下 `command 0/3` 仍是 `RL`；`PASSIVE` 下 `command 0/1/3` 仍是
  `PASSIVE`；`FIXEDDOWN` 下 `command 0/3` 仍是 `FIXEDDOWN`。

---

## 2. 四个状态：进入做什么、怎么控制、怎么退出

| 状态（`fsm_state` 字符串） | 默认实现 / 控制 | `enter()` 行为 | 运行 | 退出条件（`checkChange` + 调度器） |
|---|---|---|---|---|
| **PASSIVE**（`passive`） | `StatePassive`（共享） | 所有关节 torque=0、position=0、velocity=0；**kp=0，kd=1**；`command=0` | 空操作 | `command 2` → `FIXEDDOWN`；`command 0/1/3` → 保持 PASSIVE；**无 dwell** |
| **FIXEDDOWN**（`fixed down`） | 默认旧 PD `StateFixedDown`（没有 `down` 策略槽）；若配置了 `down` 槽则 `PolicyState(DOWN)` | 记录当前 `q_start`；`command=0`；kp=`stand_kp`（默认 80）、kd=`stand_kd`（默认 3.5）；设起始位置为 `q_start` | PD 目标：`tanh(percent)` 从 `q_start` 插值到 `down_pos`（约 1.2 s）；旧 PD 的 `checkChange` 在 `percent≥1.5`（约 **1.8 s**）后才接受切换 | dwell 后：`command 1`→`PASSIVE`；`command 2`→`FIXEDSTAND`；`command 0/3`→保持 FIXEDDOWN |
| **FIXEDSTAND**（`fixed stand`） | 默认 `PolicyState(STAND)` 绑定 `stand` 槽 = **stand_up ONNX**；未配置 `stand` 槽时回退旧 PD `StateFixedStand` | 重置策略观测/动作/EMA 状态并启动推理 worker；`PolicyState` **不清 command**（只对 DOWN 清 0）；旧 PD 入口会清 0 | `stand_up` 翻身站立；`auto_stand_to_rl` 时同时累计直立门限（见 §4.1）；**dwell 1.8 s** 后才接受切换 | dwell 后：`command 1`→`PASSIVE`；`2`→`FIXEDDOWN`；`3`→`RL`；其它 command 且自动门限满足 → `RL`，否则保持 FIXEDSTAND |
| **RL**（`rl`） | `StateRL` = `PolicyState(RL)` 绑定 `rl` 槽 = **himloco ONNX** | 重置观测历史/队列/动作；启动 500 Hz 观测、50 Hz 采样+推理 worker；不清 command | himloco 行走；`lx/ly/rx` 速度指令被策略消费 | `command 1`→`PASSIVE`；`command 2`→`FIXEDDOWN`；`command 0/3`→保持 RL；**无 dwell**；另有摔倒检测覆盖（§4.2） |

补充：

- 状态枚举在 `controller_common/common/enumClass.h`；RL controller 只构造且只映射
  `PASSIVE / FIXEDDOWN / FIXEDSTAND / RL` 四个状态（`getNextState` 其它枚举返回 invalid）。
- `FIXEDDOWN` 旧 PD 的目标 `down_pos`、`FIXEDSTAND` 旧 PD 的 `stand_pos` 来自
  `robot_control.yaml`；旧 PD 的 `stand_kp`/`stand_kd` 在 YAML 未写时用代码默认
  80 / 3.5，FIXEDDOWN 与旧 FIXEDSTAND 共用这两个增益。
- 默认 `policy_models` 只有 `rl=himloco`、`stand=stand_up`；没有 `down`。
- 状态切换不是瞬时同 tick 重进：发现目标变化后先 `FSMMode::CHANGE`，下一 tick
  `current_state_->exit()` → 新状态 `enter()` → `FSMMode::NORMAL`。
- 所有 `PolicyState`（含 RL）默认：观测 500 Hz、采样/推理 50 Hz、100 帧 ring queue；
  进入状态时从当前关节位置初始化 EMA 动作（`action_ema_alpha=0.6` 的 stand_up）。
- `on_activate` 结束后的初始状态固定为 `PASSIVE`（并立即 publish 一次 `fsm_state`）；
  `on_deactivate` 会停止当前状态的 worker。

---

## 3. 完整 command → next 状态表

`command` 是 `/control_input`（`control_input_msgs/msg/Inputs`）的 `int32 command` 字段。
`1 = PASSIVE`、`2 = FIXEDDOWN`、`3 = RL`（约定，不是通用枚举）；其它整数等价于 0
（`RL` 下保持 `RL`，`PASSIVE` 下保持 `PASSIVE`，…）。

| 当前状态 | dwell | `command 1` | `command 2` | `command 3` | 其它（含 0） | 自动转移 |
|---|---:|---|---|---|---|---|
| `PASSIVE` | 无 | `PASSIVE` | **`FIXEDDOWN`** | `PASSIVE` | `PASSIVE` | 无（除非 fall pending，见 §4.3） |
| `FIXEDDOWN` | **1.8 s** | `PASSIVE` | **`FIXEDSTAND`** | `FIXEDDOWN` | `FIXEDDOWN` | 无 |
| `FIXEDSTAND`（`auto_stand_to_rl=true`，默认） | **1.8 s** | `PASSIVE` | `FIXEDDOWN` | **`RL`** | 门限满足→**`RL`**；否则 `FIXEDSTAND` | **`RL`**（§4.1） |
| `FIXEDSTAND`（`auto_stand_to_rl=false` / 旧 PD） | **1.8 s** | `PASSIVE` | `FIXEDDOWN` | `RL` | `FIXEDSTAND` | 无 |
| `RL` | 无 | **`PASSIVE`** | **`FIXEDDOWN`** | `RL` | `RL` | 摔倒满足→**`PASSIVE`**（pending；§4.2） |

读表注意：

1. **dwell 优先**：在 `FIXEDDOWN` / `FIXEDSTAND` 进入后的 1.8 s 内，
   `checkChange` 直接返回当前状态，任何 command 1/2/3 都不生效。
   `PASSIVE` / `RL` 无 dwell，command 立即参与判定。
2. **进入 `FIXEDDOWN` 会清 command=0**（`StateFixedDown::enter` 或 `PolicyState(DOWN)::enter`），
   所以从 `PASSIVE` 发 `2` 进入 `FIXEDDOWN` 后，即使 1.8 s 后也不自动上升；
   必须**再发一次 `command 2`** → `FIXEDSTAND`。`probe` 与 rqt 宏都这么做。
3. **进入 `FIXEDSTAND` 默认不清 command**（`PolicyState::enter` 只对 DOWN 清 0）：
   从 `FIXEDDOWN` 发 `2` 切到 `FIXEDSTAND` 后，若仍保持 `command=2`，dwell 1.8 s
   结束时 `checkChange` 会看到 `2` 而退回 `FIXEDDOWN`。所以进入 `FIXEDSTAND` 后要
   释放为 `command=0`（rqt 宏在检测到 `fixed stand` 后立即发 0；状态反馈有最多约 200 ms
   刷新延迟，但远小于 1.8 s dwell，安全）。
4. 默认 `FIXEDSTAND` 是 `PolicyState(STAND)`；如果以后去掉 `stand` 槽，旧 PD 的
   `StateFixedStand`（`BaseFixedStand::enter`）会清 command=0，行为略有不同。
5. `RL` 中 `command 1/2` 的手动切换**优先于**摔倒检测；摔倒检测只在 `command ≠ 1/2`
   时生效（所以手动 `1` 进 PASSIVE 不会带 pending，不会自动站起来）。
6. `command 3` 在 `RL` 中只是保持 RL；速度控制是 `lx/ly/rx` 字段（himloco 中
   x=ly、y=−lx、yaw=−rx；`ry` 未用）。

---

## 4. 自动转移的精确条件

### 4.1 `FIXEDSTAND → RL` 自动交接（stand_up 成功判定）

代码：`PolicyState::run()` / `PolicyState::checkChange()`（`PolicyState.cpp`），
配置在 `descriptions/unitree/go2_description/config/onnx/stand_up/config.yaml`
（pytorch 目录同值）：

```yaml
auto_stand_to_rl: true
stand_complete_gravity_z: -0.90
stand_complete_joint_error: 0.35
stand_complete_hold_seconds: 0.30
```

每个 500 Hz tick（进入 `FIXEDSTAND` 后立刻开始累计，不等到 dwell 结束）：

- 用 IMU 四元数把世界重力 `(0,0,-1)` 旋转到机体系，得到 `gravity[2]`；
  直立时约 `−1.0`。
- 计算 12 个关节相对 `stand_up` 默认姿态的平均绝对误差
  `mean(|q_i − default_pos_i|)`（默认姿态已按 `joint_order` remap 到控制器顺序）。
- 条件：`gravity[2] ≤ −0.90` **且** `mean error ≤ 0.35 rad`；满足则
  `upright_ticks++`，否则清零。
- `checkChange` 只有在 **dwell 1.8 s 结束后**才考虑自动交接。此时：
  - `command 1/2/3` 仍优先，分别去 `PASSIVE/FIXEDDOWN/RL`；
  - 其它 command（通常 `0`）且 `upright_ticks ≥ round(0.30 × 500) = 150` → **RL**；
  - 否则继续 `FIXEDSTAND`，`stand_up` 继续跑。
- 因为 `upright_ticks` 从进入即累计且 dwell 占主导，若一进入就已经直立且姿态
  满足，最快在 **1.8 s dwell 结束时**切 RL（v0.0.5 实测 stand→RL 为 **1.80 s**）。
- 若一直不满足门限，会**一直留在 FIXEDSTAND**（没有失败超时/重试上限，见 §9）。
- `stand_up` `config.yaml` 的 `auto_stand_to_rl` 为 false（或旧 PD FIXEDSTAND）时
  没有自动门限，只能靠 command 3 或其它 command 切出。

### 4.2 `RL → PASSIVE` 摔倒检测

代码：`LeggedGymController::update()` 中 fall recovery 块 + `projectedGravityZ()`；
配置在 `robot_control.yaml`：

```yaml
fall_recovery:
  enabled: true
  gravity_z_threshold: -0.5   # projected gravity z > 此值视为倒（直立=-1）
  hold_seconds: 0.4           # 连续满足时间（防短暂倾斜）
  damping_seconds: 0.6        # PASSIVE 阻尼多久后调用 stand_up
```

判定（每个 500 Hz tick）：

1. 当前状态是 **RL**；
2. `command != 1 && command != 2`（手动 PASSIVE / FIXEDDOWN 时不检测摔倒）；
3. `projected_gravity_z > gravity_z_threshold`（默认 −0.5）。其中
   `projected_gz = 1 − 2(w² + z²)`，由 IMU 四元数 `(w,x,y,z)` 计算；直立约为 −1，
   倒置/侧翻接近 0/+1；`−0.5` 约对应倾斜 **>60°**；
4. 上述条件**连续**保持 `hold_seconds`（0.4 s ≈ 200 ticks）；任一个 tick 不满足就把
   `fall_detect_ticks` 清零。
5. 达到后：打 WARN 日志
   `Fall detected in RL (...): entering PASSIVE damping before calling stand_up`，
   设 `next_state = PASSIVE`、`fall_recovery_pending = true`、清计数；
   下一 tick 执行 `StatePassive::enter()`（kp=0、kd=1、command=0）。

> 检测只在 **RL** 中做；`FIXEDSTAND` / `FIXEDDOWN` 中摔倒不触发这条恢复。
> 手动 `command 1` 进 PASSIVE 不会设置 pending，因此不会自动站起。

### 4.3 `PASSIVE`（pending）→ `FIXEDSTAND` → `RL`

`fall_recovery_pending` 只在摔倒触发后为 true。此后的 PASSIVE 每个 tick 由 controller
fall 块处理（在 `StatePassive::checkChange()` 之后覆盖）：

- `command 2`：`checkChange` 已给出 `FIXEDDOWN`；fall 块取消 pending，按普通命令去
  `FIXEDDOWN`（**操作员覆盖**）。
- `command 1`：取消 pending，保持 PASSIVE（手动要求阻尼，不自动恢复）。
- 其它 command（通常 `0`）：`damping_ticks++`；累计到
  `round(damping_seconds × 500) = 300` ticks（0.6 s）→ `next_state = FIXEDSTAND`，
  pending=false，然后 `stand_up` 运行、按 §4.1 自动回 `RL`。
- 阻尼期间 `StatePassive` 不主动发运动命令；`enter()` 已把 command 清 0。
  如果你用 rqt 宏正在操作又恰好触发 fall recovery，宏的 command 也可能成为“其它
  command”；宏超时/取消会发 0，详见 §8 和已知问题。
- `fall_recovery_pending` 在进入任何非 PASSIVE 状态时会被清掉；再次进入 RL 后重新
  开始检测。
- 关闭方式：`fall_recovery.enabled: false`（或改阈值/时间）。触发阈值/时间没有做
  范围校验（只校验 `hold_seconds`、`damping_seconds` ≥ 0）。

![摔倒检测与自动恢复流程](diagrams/go2_rl_fall_recovery.png)

- 图源：[diagrams/go2_rl_fall_recovery.excalidraw](diagrams/go2_rl_fall_recovery.excalidraw)
- 左侧 ① 检测（仅 RL），右侧 ② PASSIVE 阻尼 → ③ stand_up → ④ 自动回 RL。
- 图里写的是每个 tick 的**判定顺序**：先 `run()` + `checkChange()`（command 1/2 的普通
  切换优先），再用 fall 块覆盖 `next_state`。

---

## 5. command 清 0：先记牢

`/control_input` 的 `command` 是**锁存**的（controller 保存最后一条消息的值），
状态 `enter()` 可能会把它改掉：

| 进入的状态 | 是否把 command 清 0 | 结果 |
|---|---:|---|
| `PASSIVE`（`StatePassive`） | ✅ | 阻尼期间不会因旧 command 自动切换；要出去需重新发 `2` |
| `FIXEDDOWN`（默认 `StateFixedDown` / `PolicyState(DOWN)`） | ✅ | 从 PASSIVE 发 2 进入后，保持 0；dwell 后需**再发 2** 才去 FIXEDSTAND |
| `FIXEDSTAND`（默认 `PolicyState(STAND)`） | ❌ | 从 FIXEDDOWN 发 2 进入后若仍保持 2，dwell 结束后会退回 FIXEDDOWN；必须释放 0（或发 3 去 RL） |
| `FIXEDSTAND`（旧 PD `StateFixedStand` fallback） | ✅ | 仅在没有 `stand` 槽时；此时不需要手动释放 |
| `RL`（`StateRL` / `PolicyState(RL)`） | ❌ | 从 FIXEDSTAND 发 3 进入后 command 仍为 3；RL 下 3 保持 RL；平时发 0 也保持 RL |

> 脚本操作时：`1.8 s dwell` 结束后再发目标 command，并在进入 `FIXEDSTAND` 后及时
> 发 `command=0` 释放。rqt 的「一键翻身站立」宏就是按这个时序做的。

---

## 6. 参数、时间与 tick 对照（500 Hz）

| 参数 | 默认 | 位置 | 说明 / tick |
|---|---:|---|---|
| controller `update_rate` | 500 Hz | `robot_control.yaml` / `controller_manager` | FSM 与观测的主 tick；`imu` / `joint_states` 广播也按此频率 |
| 观测率 / 推理率 / 队列 | 500 Hz / 50 Hz / 100 帧 | `rl_quadruped_controller.ros__parameters` | `StateRL`、`PolicyState` 共有；sampler/inference 线程；进入 RL 时重置 |
| FIXEDDOWN / FIXEDSTAND dwell | **1.8 s**（≈900 ticks） | 代码：`PolicyState` 构造器 `lround(1.8*freq)`；旧 PD `StateFixedDown` 的 `percent<1.5`（1.2 s 插值） | `PASSIVE` / `RL` 无 dwell；dwell 期间忽略 command |
| `fall_recovery.enabled` | `true` | `robot_control.yaml` | 关闭后只有手动 command 切换，无自动阻尼→站起 |
| `fall_recovery.gravity_z_threshold` | `−0.5` | 同上 | `projected_gz > 此值` 视为倒（约 >60°；直立约 −1） |
| `fall_recovery.hold_seconds` | `0.4 s`（200 ticks） | 同上 | 连续满足才触发；瞬时倾斜/跳跃不触发（需持续 >0.4 s） |
| `fall_recovery.damping_seconds` | `0.6 s`（300 ticks） | 同上 | PASSIVE 阻尼多久后切 FIXEDSTAND |
| `stand_complete_gravity_z` | `−0.90` | `config/onnx/stand_up/config.yaml` | `gravity[2] ≤ 此值` |
| `stand_complete_joint_error` | `0.35 rad` | 同上 | 12 关节平均绝对误差上限 |
| `stand_complete_hold_seconds` | `0.30 s`（150 ticks） | 同上 | 门限连续满足时间；从进入 FIXEDSTAND 即开始累计 |
| `auto_stand_to_rl` | `true` | 同上 | 关闭则 FIXEDSTAND 不会自动切 RL |
| `stand_kp` / `stand_kd`（旧 PD） | 80 / 3.5 | 代码默认（YAML 可覆盖） | 仅默认 down / fallback stand PD 使用；stand_up 模型有自己 manifest 的 kp/kd |
| `observation_queue_size` | 100 | `robot_control.yaml` | 500 Hz 观测 ring；sampler 锁 50 Hz |
| 默认策略槽 | `rl=himloco`、`stand=stand_up` | `robot_control.yaml` → `policy_models` | 都在 `config/onnx/...`（默认 backend=onnx）；没有 `down` 槽 |

**实测时序**（v0.0.5，默认配置，MuJoCo）：

```text
configured controller 后 +0.34 s  passive → fixed down（probe 发 2）
                      +3.09 s  fixed down → fixed stand（dwell 后 probe 再发 2）
                      +4.90 s  fixed stand → rl（自动交接；stand 阶段实测 1.80 s）
```

摔倒恢复强制状态机测试（临时把 `gravity_z_threshold` 设为 `−1.5`，强制“永远判倒”）：

```text
进入 RL  →  ~0.40 s  WARN Fall detected → PASSIVE
         →  ~0.60 s  Fall recovery: PASSIVE damping complete → FIXEDSTAND
         →  ~1.80 s  自动 → RL
         （循环可重复；默认阈值下 himloco 前行 6 s 未误触）
```

> 以上是**状态机与时序**证据；不代表真实摔倒/任意姿态的物理恢复已验证。
> 真实物理摔倒未验证、检测量单薄、失败无重试上限等见 §9 与 [todo.md](../../todo.md)。

---

## 7. 典型时序：正常站立 & 摔倒恢复

### 7.1 正常翻身站立（`rl_pipeline_probe` / 手动 / rqt 一键）

```text
[controller active]  PASSIVE
   │  /control_input: command=2
   ▼
FIXEDDOWN（清 command=0；旧 PD tanh 1.2 s 插向下探；dwell 1.8 s）
   │  等 ≥1.8 s；再发 command=2
   ▼
FIXEDSTAND（PolicyState, stand_up ONNX；dwell 1.8 s，同时累计 upright 门限）
   │  gravity_z≤−0.90 且 mean|q−q_default|≤0.35 持续 0.30 s
   │  （command 1/2/3 仍可优先覆盖）
   ▼
RL（himloco；command=0/3 保持；lx/ly/rx 速度；无 dwell）
```

`FIXEDDOWN` 的 PD 在 1.2 s 内以 `tanh(percent)` 平滑地从进入时关节位置插到
`down_pos`；`percent` 在 1.8 s 时才到 1.5 的 dwell 门限，所以 `down→stand` 不能早于
约 1.8 s。`FIXEDSTAND` 的自动交接从 1.8 s dwell 结束后才被 `checkChange` 采纳；如果
早就满足直立门限，切换发生在 dwell 结束时（约 1.8 s），否则继续等待并重新累计
0.3 s。

### 7.2 摔倒自动恢复

```text
RL 运行（command 0/3，速度 lx/ly/rx）
   │  projected_gz > −0.5 连续 0.4 s（command ≠1/2）
   ▼
WARN Fall detected → PASSIVE 阻尼（kp=0、kd=1、command=0；pending=true）
   │  0.6 s 阻尼（期间 command 1/2 可取消 pending）
   ▼
FIXEDSTAND → stand_up ONNX（dwell 1.8 s + 直立门限 0.3 s）
   │  门限满足
   ▼
RL（himloco）
```

- 若阻尼期间按 `1`：取消 pending，保持 PASSIVE（手动要求阻尼）。
- 若阻尼期间按 `2`：取消 pending，进入 FIXEDDOWN。
- 若 `fall_recovery.enabled=false`：不检测摔倒；由人工 command 1/2 接管。
- 手动 `command 1` 进入的 PASSIVE 不带 pending，**不会**自动调用 stand_up。
- FIXEDSTAND / FIXEDDOWN 中不检测摔倒；没有“恢复失败 → 重试/报警”的状态。

### 7.3 command 覆盖示例

| 当前状态 | 操作 | 结果 |
|---|---|---|
| `PASSIVE` | 发 `command 2` | 进 FIXEDDOWN（清 command=0）；dwell 后需再发 2 才上站 |
| `RL` | 发 `command 1` | 立即 PASSIVE 阻尼（手动，无 pending） |
| `RL` | 发 `command 2` | 立即 FIXEDDOWN（清 command=0；dwell 后需再发 2 才上站） |
| `FIXEDSTAND` | 发 `command 3`（dwell 后） | 立即 RL（不等自动门限） |
| `FIXEDSTAND` | 发 `command 2`（dwell 后） | 回 FIXEDDOWN（清 command=0） |
| `FIXEDSTAND` | 发 `command 1`（dwell 后） | 回 PASSIVE 阻尼 |
| `FIXEDDOWN` | 发 `command 1`（dwell 后） | 回 PASSIVE 阻尼 |

---

## 8. 无手柄 rqt 页怎么驱动状态机

页面：`commands/rqt_rl_fsm_control`（rqt_gui_py 插件，`scripts/run_rqt_control.sh`）。
它只做两件事：发布 `/control_input`（command + lx/ly/rx）、订阅
`/rl_quadruped_controller/fsm_state` 显示/推进。

![rqt 一键翻身站立宏](diagrams/go2_rl_stand_macro.png)

- 图源：[diagrams/go2_rl_stand_macro.excalidraw](diagrams/go2_rl_stand_macro.excalidraw)
- 状态反馈：`/rl_quadruped_controller/fsm_state`（`std_msgs/msg/String`，值
  `passive` / `fixed down` / `fixed stand` / `rl`；`on_activate`、每次切换都发，
  并以 5 Hz 刷新；`transient_local` QoS，晚打开页面也能拿到当前值）。
- 「一键翻身站立」是 **20 Hz QTimer 状态驱动宏**（不是单次发命令）：
  1. 起点读状态：`RL` → 发 `command=1` 等 `passive`；`PASSIVE` → 直接下一步；
     `FIXEDDOWN` → 跳到保持阶段；`FIXEDSTAND` → 已完成（等自动切 RL）。
  2. `PASSIVE`：持续发 `command=2`，等 `fixed down`。
  3. `FIXEDDOWN`：发 `command=0` 保持 **2.0 s**（>1.8 s dwell）。
  4. 再发 `command=2`，等 `fixed stand`；**一收到 `fixed stand` 立刻发 `command=0`**
     （否则 dwell 1.8 s 后 command 2 会把状态退回 FIXEDDOWN）。
  5. `FIXEDSTAND`：`stand_up` 门限满足后自动交接到 `RL`；宏完成。
- 取消/超时：点击「停止 / 取消宏」立即发 `command=0` 与零速度。宏的等待超时约
  3–6 s；若 fall recovery 或外部命令抢走状态，宏不会重新规划完整链路，只能按当前状态
  做有限重试（如回到 to_down）或在超时后取消发 0（该并发场景未验证）；重新点按钮即可。
- 其它按钮：
  - **阻尼 PASSIVE (1)**：持续发 1 直到 `passive`（含等当前 dwell 结束）。
  - **趴下 FIXEDDOWN (2)**：持续发 2 直到 `fixed down`，然后发 0 保持趴下。
  - **进入 RL himloco (3)**：仅在 `FIXEDSTAND` 时持续发 3 等 `rl`（或已在 `rl`）。
  - **RL 速度**：`ly/lx/rx` 的发送/停止；只在页面状态为 `rl` 时发送；**不是连续摇杆**，
    一次发送后 controller 锁存速度，要停车必须点「停止移动」；无 deadman/看门狗。
  - **停止 / 取消宏**：只发 `command=0` + 零速度，不改变 FSM 状态（RL 中会保持 RL）。

> v0.0.5 逐项实机点测的只有「一键翻身站立」：日志看到
> `passive → fixed down → fixed stand → rl`，页面同步到 RL（截图
> `docs/validation/v0.0.5/rqt_rl_fsm_control.png`）。其它按钮是同一套命令逻辑，但**未逐项实机点测**。
> 自动摔倒恢复不依赖 rqt 页；页面只是手动覆盖入口。

---

## 9. 边界与已知问题（先看这里）

已实现 ≠ 安全验收。当前主要缺口：

- **真实物理摔倒未验证**：只做了阈值 `−1.5` 的强制触发状态机环测试；未在 MuJoCo 里实际
  推倒/侧翻后再验证 gravity 触发 + stand_up 恢复。
- **检测量单薄**：只看 IMU `projected_gz > −0.5` 连续 0.4 s；没有 base height / 足端接触 /
  关节姿态；跳跃、爬楼、高台边缘的大姿态动作可能误触；阈值未调参。
- **只覆盖 RL**：FIXEDSTAND / FIXEDDOWN 中摔倒不触发“阻尼→stand_up”。
- **stand_up 只在固定趴下姿态验证过**；任意倾倒/侧仰后是否可起未验证；无恢复失败判定。
- **失败会停滞**：stand_up 一直起不来时无超时、无重试上限、无 fallback/告警，会一直留在
  FIXEDSTAND 尝试。
- **无恢复统计 / 安全动作**：无计数、指标、bag；无看门狗/急停/扭矩关断。
- **rqt**：只逐项测过一键站立；速度 latched 无 deadman（页面崩溃可能保持最后速度）；
  无连续摇杆、无快捷键/急停、topic/namespace 写死、controller 停止后状态显示可能过期；
  domain 默认 0 需对齐；GUI 无自动化测试。
- 完整问题/风险清单见
  [todo.md — 「已知问题 / 风险记录：摔倒恢复 & rqt 手动页」](../../todo.md#已知问题--风险记录摔倒恢复--rqt-手动页2026-12-26)。

---

## 10. 流程图怎么画 / 怎么改

图不是截图，也不是 mermaid；是**可编辑的 Excalidraw 场景**：

| 图 | PNG（文档展示） | Excalidraw 源（可拖进 excalidraw.com 编辑） |
|---|---|---|
| 总览：主流程 + 自动路径 + command 回退 | [go2_rl_fsm_overview.png](diagrams/go2_rl_fsm_overview.png) | [go2_rl_fsm_overview.excalidraw](diagrams/go2_rl_fsm_overview.excalidraw) |
| 摔倒检测 → 阻尼 → stand_up 流程图 | [go2_rl_fall_recovery.png](diagrams/go2_rl_fall_recovery.png) | [go2_rl_fall_recovery.excalidraw](diagrams/go2_rl_fall_recovery.excalidraw) |
| rqt 一键翻身站立宏时序 | [go2_rl_stand_macro.png](diagrams/go2_rl_stand_macro.png) | [go2_rl_stand_macro.excalidraw](diagrams/go2_rl_stand_macro.excalidraw) |

三个场景由标准库 Python 脚本生成：
[diagrams/build_diagrams.py](diagrams/build_diagrams.py)。它只生成 `.excalidraw` JSON；
PNG 用 **官方 `@excalidraw/cli`**（v1.4.0，本地 Chrome/firefox 渲染；Excalifont 手写字体 +
圆角 + 手绘 wiggle + pastel 配色），所以和 [excalidraw.com](https://excalidraw.com/) 的
白板风格一致。

### 10.1 在 excalidraw.com 手工编辑

1. 打开 <https://excalidraw.com/> → **File → Open** / 直接把 `.excalidraw` 拖进画布；
2. 所有卡片、文字、箭头、菱形都是 Excalidraw 原生元素，可单独移动/改字/调色；
   卡片是 group（卡片 + 文字一起移动），箭头是手工路由的多段 arrow（free points）；
3. 导出 PNG（建议 background on、scale 1.5–2）；或用下方命令重新渲染；
4. 改动状态机时请**同步**更新：
   `README.md` 的表/条件、`build_diagrams.py` 的文案与布局、重渲染的 PNG，
   以及 `RlQuadrupedController.cpp` / `PolicyState.cpp` / `robot_control.yaml`。

### 10.2 命令行重绘

在仓库根目录（需要 Python 3 和 `node`+`pnpm`；PNG 渲染还需已安装 Chrome/Chromium/Edge/Firefox）：

```bash
# 1) 重新生成三个 .excalidraw（默认写到脚本所在目录；也可用 DIAGRAM_OUT 指到别处）
python3 docs/state_machine/diagrams/build_diagrams.py

# 2) 用官方 Excalidraw CLI 渲染（Linux/macOS 一般不用传 --browser-path）
pnpm dlx @excalidraw/cli@1.4.0 render \
  docs/state_machine/diagrams/go2_rl_fsm_overview.excalidraw \
  --out docs/state_machine/diagrams/go2_rl_fsm_overview.png \
  --scale 1.5
# 同样处理 go2_rl_fall_recovery / go2_rl_stand_macro
```

Windows 上如果自动发现 Chrome 失败，在命令后加：

```powershell
--browser-path "C:\Program Files\Google\Chrome\Application\chrome.exe"
```

> 本机实际渲染：`@excalidraw/cli@1.4.0` + Chrome，Windows；中文文字用系统
> 字体回退（Excalifont 本身无 CJK），所以中文是 sans 字形、拉丁/数字是 Excalifont 手写体，
> 这也是 Excalidraw 混合语言时的正常观感。若换机器中文显示成方块，给 CLI 加
> `--fonts-url` 指向 CJK 字体镜像/本地目录；或在 excalidraw.com 中用浏览器字体回退编辑。

### 10.3 图的约定（便于以后扩展）

- 状态卡片：蓝=PASSIVE、黄=FIXEDDOWN、紫=FIXEDSTAND、绿=RL；红色虚线=摔倒保护路径，
  绿色实线=自动交接，深色实线=command。
- 主线只画主流程 + command 回退；完整 command 映射在 §3 表里，改映射时以表为准并同步图。
- 布局坐标写在 `build_diagrams.py`；`Scene` 的 `arrow()` 接收绝对坐标的折线点
  （自动归一化成 Excalidraw points）；`card()`/`note()`/`text_box()` 负责分组和居中。
- 以后加入新技能状态（爬楼、高台、纯盲走等）时，请增一张新 overview 或在总览上扩展，
  并同步更新本文 §2/§3/§4 与 `PolicyTransition.h` 的映射表（当前只有 rl/stand/down 三槽、
  四个状态被 FSM 使用）。

---

## 附：关键文件速查

| 看什么 | 去哪里 |
|---|---|
| FSM 调度、fall recovery、`fsm_state` 发布 | `controllers/rl_quadruped_controller/src/RlQuadrupedController.cpp` |
| 摔倒参数 / 槽位 / 观测率 / backend | `descriptions/unitree/go2_description/config/robot_control.yaml` |
| `FIXEDSTAND→RL` auto gate、dwell、命令 | `controllers/rl_quadruped_controller/src/FSM/PolicyState.cpp` |
| command 映射（RL/STAND/DOWN） | `controllers/rl_quadruped_controller/include/rl_quadruped_controller/FSM/PolicyTransition.h` |
| PASSIVE 阻尼 / 旧 FIXEDDOWN / 旧 FIXEDSTAND | `libraries/controller_common/src/FSM/StatePassive.cpp`、`StateFixedDown.cpp`、`BaseFixedStand.cpp`；`controllers/rl_quadruped_controller/src/FSM/StateFixedStand.cpp` |
| stand_up 门限与默认姿态 | `descriptions/unitree/go2_description/config/onnx/stand_up/config.yaml`（+ pytorch 副本） |
| rqt 页面与宏 | `commands/rqt_rl_fsm_control/rqt_rl_fsm_control/fsm_control.py`、`README.md` |
| 实测记录、视频 | `docs/validation/v0.0.5/README.md` |
| 未解决问题 | `todo.md`（尤其开头「已知问题 / 风险记录」） |
