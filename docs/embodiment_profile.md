# 多本体策略控制：动态 DOF 与状态机 profile（设计稿，未全部实现）

> 状态：**动态关节数已实现（v0.0.7）**；**状态机 profile/配置化仍是设计稿，尚未实现**
> （见 [todo.md](../todo.md) §4）。**v0.0.8 已落地第一个非四足实例：G1 29-DoF 人形
> passive-only**（description + `HardwareUnitreeG1` + `passive_only`；无策略/无行走；
> 见 [g1_description/README.md](../descriptions/unitree/g1_description/README.md)）。本文回答
> “一个 RL 控制器能否接手指/轮足/人形、状态机能否动态配置”，并固定下一步的实现边界。

## 1. 已确定的原则

1. **关节数量不写死**：controller 初始化配置 `joints`（`robot_control.yaml`）是唯一来源；
   `N = joints.size()`。manifest 的 `num_of_dofs`、joint 顺序、kp/kd、clip、default pose 等
   长度都按 N 校验。Go2 只是 N=12 的一个实例。
2. **共同机制放代码，差异放 description/profile**：状态机框架、状态基类、通用 guard、观测/
   动作流水线和推理后端共用；状态集合、policy slot、转移条件、目标姿态、阈值、动作绑定由
   每个本体的 profile 描述。
3. **不是“万能 FSM”**：不是把任意行为写成 YAML 再解释执行；配置只引用**已注册的 state /
   guard / action 类型**，传入参数。新增一种行为（例如全身平衡控制器）仍需要一小段 C++，
   但不必为每个机器人复制整套 controller。
4. **一个策略核，可以是多个 controller 实例**：同一个机器人若需要全身策略 + 灵巧手策略
   并行，应按关节组拆成两个 controller（各自 `joints`/接口不重叠），或由一个 skill 协调器
   调度；不要求单个 controller 同时拥有所有关节。`controller_manager` 同一 interface 只能被
   一个 controller claim。

## 2. 当前状态机仍是 C++ 固定逻辑（v0.0.7）

- `LeggedGymController` 固定 `PASSIVE / FIXEDDOWN / RL`；`StateRL` 固定 `stand_up → locomotion`
  两 phase；`PolicyTransition` 固定 command 1/2 映射；`StateFixedDown` 的目标来自 `down_pos`；
  fall recovery/StandUp Action 也按四足语义写在 controller 中。
- 已动态化的部分：关节数、观测/动作/命令数组、共享 `StateFixedDown` / `BaseFixedStand` 的
  目标/起点向量。**动作语义目前仍全部是“N 个关节位置目标”**（`action_scale * action +
  default_dof_pos` + kp/kd），command 仍是 3 维速度 + 整型 command。

## 3. 目标：profile 描述状态图，通用引擎执行

建议把 `robot_control.yaml`（或独立 `embodiment.yaml`）中的 `fsm` 段作为 profile；下例是
**草案，字段名未定，尚未实现**：

```yaml
# 草案：示意，不是当前可加载的配置
fsm:
  initial: passive
  states:
    passive:
      type: passive                      # 已注册 state 类型：N 关节阻尼
      transitions:
        - {when: {command: 2}, to: fixed_down}
    fixed_down:
      type: fixed_down                   # 通用 PD 轨迹 state
      target: down_pos                   # N 长 per-joint 向量
      dwell: 1.8
      transitions:
        - {when: {command: 1}, to: passive}
    rl:
      type: policy_phases                # 通用“策略 slot 序列 + gate”
      phases:
        - name: stand_up
          slot: stand
          min_duration: 1.8
          gate:
            type: upright_and_joint_error # 已注册 guard 类型
            gravity_z: -0.90
            joint_error: 0.35
            hold: 0.30
          next: locomotion
        - name: locomotion
          slot: rl
      transitions:
        - {when: {command: 1}, to: passive}
        - {when: {command: 2}, to: fixed_down}
  actions:
    stand_up:
      handler: standup                    # 已注册 action handler（当前 StandUp Action）
      # 进入/取消/成功/失败的目标状态与 phase 由 profile 或 handler 配置
  fall_recovery:
    from: [locomotion]
    when: {type: projected_gravity_z_above, value: -0.5, hold: 0.4}
    then: {type: damp_and_stand_up, damping: 0.6}
```

共用的引擎/代码：

- `FSMState` 基类、状态切换/生命周期、命令锁存与 action 队列；
- 通用 state 类型：`passive`、`fixed_down`、`policy_phases`（或更通用的 `policy`）、可选 `hold`；
- 通用 guard：command、时间/最短 dwell、投影重力、关节误差、hold 时间、手动/自动触发；
- 通用 action handler：StandUp（可配置或按本体提供）、skill 触发/取消；
- profile 加载与静态校验：引用的 state/slot/action 必须存在、目标姿态长度 == N、未知字段/
  guard 报错、profile 不完整时初始化失败（不静默 fallback 到 Go2 语义）。

留在 C++ 的：

- 具体 guard/state/action 的实现（例如“摔倒后先阻尼再站起”这个动作）；
- 安全相关逻辑（急停/超时/输出限制）、观测/动作解码与硬件接口；
- 人形全身控制等新控制算法；profile 只做组合，不负责发明算法。

## 4. 各本体的 profile 预期（不是已实现）

| 本体 | 关节/动作 | 状态机/profile |
|---|---|---|
| Go2（现有） | N=12，位置 action + 3 维速度 command | `PASSIVE/FIXEDDOWN/RL(stand_up→locomotion)`；StandUp Action；四足 fall recovery；**作为第一个 profile 保持行为等价** |
| **G1 29-DoF（v0.0.8 已落地 passive-only）** | 29，`unitree_hg` LowCmd/LowState；当前无策略/无 action 语义 | **只有 `passive_only: true` 的 PASSIVE 阻尼**（无 policy_models，忽略 command/StandUp）；MuJoCo `-r g1`，WSL 用 eth4；站立/行走/profile 化未做 |
| AS2-W 轮足 | 16（12 腿 + 4 轮）；腿位置 + 轮速度/力矩；轮速/接触观测 | 例如 `PASSIVE → STAND → DRIVE` 或 policy phases；`fixed_down/stand` 可选；`unitree_hg` 硬件插件 |
| 人形 | 通常 20–40+；全身关节组动作 | 例如 `PASSIVE/BALANCE/WALK`；可能多个 policy 或独立 skill；may need model-based/whole-body checks |
| 灵巧手/手指 | 每手 6–20+；位置/力矩/触觉观测 | 通常只需 `PASSIVE/POLICY` 或 grasp skill；高频率/多手并行时可单独 `hand_rl_controller`（共享策略核，不复用四足站起 FSM） |

动作/观测语义仍是动态 DOF 之外的独立扩展点：轮速/力矩 action、触觉/接触 observation、
per-joint command 类型仍是 todo（§4/§5）。

## 5. 落地顺序

1. **已完成（v0.0.7）**：动态 DOF；`joints`/`num_of_dofs` 校验；观测/动作/命令/共享 fixed
   state 动态分配；4-DOF manifest 单测；Go2 MuJoCo probe / Webots smoke 回归。
2. **下一步（未做）**：profile schema + loader + 静态校验；把 `stand_up → locomotion` 的
   phase/guard/min_duration 从 `StateRL` 中抽成通用配置；Go2 profile 输出与当前 FSM 等价
   （保持 StandUp Action/cancel/fall recovery/rqt 行为）；补 profile 校验与等价性测试。
3. 再把外层 `PASSIVE/FIXEDDOWN/RL` 状态图和 command/action 映射完全 profile 化，新增
   AS2-W profile（先接 16-DOF 与轮 action）。
4. 人形、灵巧手：分别新增硬件插件/观测源与 profile（或独立薄 controller），不复制推理核。

## 6. 相关

- [controllers/rl_quadruped_controller/README.md](../controllers/rl_quadruped_controller/README.md) — 当前 manifest / 接口 / 槽位
- [todo.md](../todo.md) §4/§5 — 多技能 FSM、配置化、AS2-W 开放项
- [descriptions/unitree/as2w_description/README.md](../descriptions/unitree/as2w_description/README.md) — AS2-W 接入缺口
- [docs/state_machine/README.md](state_machine/README.md) — 当前 Go2 状态机权威说明
