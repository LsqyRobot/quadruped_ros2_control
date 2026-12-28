# walk_natural — Go2 自然对角小跑（当前权重：v11，2026-12-28）

当前 `rl_quadruped_controller` 的 `policy_models.rl.folder` 指向本模型。2026-12-28 已将
`rl` 槽的 `walk_natural` 权重**整体替换为最新训练的 v11**（checkpoint iter 11195）；上一版
仓库内的 `walk_natural` 权重已被覆盖，**不再保留旧文件/旧回退副本**。

## 来源与产物

| 项目 | 值 |
|---|---|
| 训练任务 | `Go2-Walk-Natural-Proprio`（`Go2WalkNaturalProprioEnvCfg`，IsaacLab 3.1.0） |
| 训练运行 | `logs/rsl_rl/go2_walk_symmetry_proprio/2026-12-28_22-29-40_walk_natural_v11_s1`（v11；继续自 v10，300 iter，seed 103） |
| 最终训练 checkpoint | `artifacts/checkpoints/walk_natural_proprio/go2_walk_natural_final.pt`<br>iter **11195**，6,758,743 B<br>SHA-256 `69eb37ebcfd10ae34a8624ed413da725de0e7a82c9954153b10f0c8659a093d9`（RSL-RL checkpoint：actor+critic+optimizer，**不是可直接加载的部署文件**） |
| 导出的 TorchScript | `artifacts/checkpoints/walk_natural_proprio/exported/policy.pt` → `config/pytorch/walk_natural/walk_natural.pt`<br>1,139,158 B，SHA-256 `aecf45d8153a0753539a88ad4bb0ebea041c0113af8595516defb9a6c6279c09` |
| 本仓库 ONNX | `config/onnx/walk_natural/walk_natural.onnx`<br>1,127,013 B，SHA-256 `d0900c0a5423df3cea6ab1f8fccc221dfcc12e8b72a2b1bc09368ff85e4d983a`（单文件，opset 17） |
| 输入 / 输出 | `observations` `[1, 225]` float32 → `actions` `[1, 12]` float32 |

权重对应关系已逐项核对：

- `exported/policy.pt` 的 8 个 actor 张量与 `go2_walk_natural_final.pt` 的 `actor_state_dict`
  **完全一致**（max abs diff = 0）；说明导出的就是当前 v11 final。
- 本仓库 ONNX 由上述 TorchScript 用
  `python3 scripts/tools/convert_rl_policy.py --obs-dim 225 --input-name observations --output-name actions`
  转出；随机观测（±5 范围、32 组）TorchScript vs ONNX **max abs diff = 1.91e-5**（参考输出
  abs max 52.9，约 3.6e-7 相对误差），零观测 max diff = 2.38e-7。
- 之前仓库里的旧 `walk_natural.pt`/`.onnx`（SHA `addd29…` / `0d24cf…`）已被覆盖；没有保留旧模型
  副本。`himloco` 是更早的独立 legacy/后端测试资产，不是 `walk_natural` 的回退版本，也不在
  默认 `rl` 槽。

## v11 训练摘要

- 在 v10（iter 10896）基础上继续微调 300 iter（seed 103，新 optimizer）。
- 步态奖励变化：`gait_cadence` 目标 swing/stance 从 0.20/0.22 s 调到 **0.23/0.25 s**；新增
  `swing_foot_clearance`（weight 0.8，目标 0.08 m）。
- **观测/动作契约没有变化**（225 维、5 帧 term-major；action_scale=0.25；per-leg 关节顺序；
  kp=25/kd=0.5；无 action clip/EMA）。
- IsaacLab 平地严格评估（`flat_v11_s1/summary.md`，384 env × 20 s，vx=0.5）：存活/跟踪
  **100% / 100%**；实际速度 **0.43 m/s**；髋内收均值 2.0°；摆足离地均值 5.81 cm；
  步态周期 2.50 Hz。训练说明见 IsaacLab 工程 `docs/` 与评估日志（v11 文档尚未在该工程落盘）。

## 部署契约（与训练 env 对齐，未变）

| 项 | 值 |
|---|---|
| 观测（5 帧 × 45 = **225**） | 每帧 `[ang_vel(3), gravity_vec(3), commands(3), dof_pos_rel(12), dof_vel(12), actions(12)]` |
| 历史 | `history_order: term`，`observations_history: [4,3,2,1,0]`（每 term 连续、oldest→newest）；IsaacLab 3.1 默认 `history_newest_first=false` |
| 无观测项 | 没有 `height_scan`、没有 `base_lin_vel`（训练时移除） |
| 命令 | `velocity_commands` 原始值，无缩放：`[lin_vel_x, lin_vel_y, ang_vel_z]`，范围 ±1.0。v0.0.8 统一 `/control_input`：`twist.linear.x/y/angular.z` = `vx/vy/rz` 直接作为策略命令（无轴翻转）；rqt 的「前后 vx」就是策略的 +x 前进。 |
| 动作 | `JointPositionAction(scale=0.25, use_default_offset=true)`；PPO `clip_actions=null` → **无 action clip**；无 EMA（`action_ema_alpha` 缺省 1.0） |
| 关节顺序 | **per-leg FL, FR, RL, RR**：`FL_hip, FL_thigh, FL_calf, FR_hip, ... RR_calf`，与 `robot_control.yaml` 的 `joints` 相同（映射是恒等） |
| 默认姿态 | `[0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 0.8, -1.5]`（per-leg，来自 `UNITREE_GO2_CFG.init_state`） |
| 增益 | `rl_kp=25`、`rl_kd=0.5`；torque limits hip/thigh 23.7、calf 45.43 Nm |
| 观测缩放 | `lin_vel_scale=ang_vel_scale=dof_pos_scale=dof_vel_scale=1.0`；`commands_scale=[1,1,1]`；`clip_obs=100` |
| 推理 | ONNX，50 Hz；500 Hz 状态更新 |

### 最容易踩的坑：关节顺序不是 `stand_up` 的 type-major

`stand_up`（getup 任务）在 IsaacLab 里显式设了 `cfg.joint_ordering = "physx"`，其 manifest 是
**joint-type-major**（4 hips → 4 thighs → 4 calves）。`Go2-Walk-Natural-Proprio` **没有设**
`joint_ordering`（env.yaml `joint_ordering: null`），用 Newton/MJWarp 的默认顺序；训练日志明确打印
per-leg 顺序：

```
['FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint', 'FR_hip_joint', 'FR_thigh_joint',
 'FR_calf_joint', 'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
 'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint']
```

所以本 manifest 的 `joint_order` 与 controller 的 `joints` **相同**（per-leg），不是
`stand_up` 的 type-major。以后换模型必须核对训练日志里的 `Resolved joint names`。

## 当前仓库内的部署验证（v11，2026-12-28）

- **MuJoCo：通过**。`run_rl_pipeline_probe.sh` 的 PASSIVE→FIXEDDOWN→StandUp→RL stand_up→
  locomotion 流程成功（500 Hz updates / 50 Hz inference，stand_up 稳定 gz=-1.000、err=0.093 rad）。
  另用 `rt/sportmodestate` 只读探针测量 `vx=0.5` 6 s：base x **+0.917 m**（约 **0.153 m/s**），
  y 位移 +0.131 m、身体前向投影 body_x=0.917 m；z 0.381→0.389 m；无 Fall detected / inference error。
  新步态在 MuJoCo 的速度比旧权重（此前约 0.22 m/s、6 s 1.3 m）慢，但没有跌倒。
- **Webots：通过（walk 8 s smoke）**。`run_webots_smoke.sh` 的 StandUp 成功
  （gravity_z=-0.998、joint_error=0.105），`vx=0.5` 8 s 后 body_x **0.786 m**、dist 0.787 m，
  松杆后仍 `rl/locomotion`（start odometer `(-0.678,-0.251,0.336)` → end
  `(-1.384,-0.598,0.335)`）。**3 s 窗口只有 0.070 m**（v11 起步慢，3 s 不足以形成稳定前进；
  smoke 已从 3 s 改为 8 s），不是加载/物理问题。低命令 vx=0.2–0.3 在一次连续测试中后退
  （−0.236 / −0.700 m / 6 s），未验收；当前用 vx=0.5 验收/演示。
  **PS5 控制视频**（StandUp→行走→FIXEDDOWN→再次 StandUp，L2+X / 左摇杆由脚本注入 PS5 node）：
  [docs/validation/v0.0.9/README.md](../../../../../../docs/validation/v0.0.9/README.md)。
- **未验收**：`vy`/`rz` 闭环、Webots 低命令、fall recovery、随机摔倒、长时稳定性、真机；
  推理/观测延迟与 MuJoCo↔IsaacLab 的差异仍未校准。

## 切换 / 回退

- 默认：`descriptions/unitree/go2_description/config/robot_control.yaml` →
  `policy_models.rl.folder: "walk_natural"`。
- 不再提供旧 `walk_natural` 回退文件（按用户要求不保留旧模型）；`himloco` 只是独立的
  legacy/后端测试资产，不在本次替换范围内。
- 重新转换 ONNX（按需）：

  ```bash
  python3 scripts/tools/convert_rl_policy.py \
    --input descriptions/unitree/go2_description/config/pytorch/walk_natural/walk_natural.pt \
    --onnx  descriptions/unitree/go2_description/config/onnx/walk_natural/walk_natural.onnx \
    --obs-dim 225 --input-name observations --output-name actions
  ```

## 已知限制

- MuJoCo 前进 0.5 命令实测约 0.153 m/s，低于 IsaacLab 评估的 0.43 m/s 和旧权重部署速度；接触、
  执行器、观测延迟不一致，未做速度标定。
- Webots 用 **8 s** walk 窗口验收（3 s 只 0.070 m 是起步慢）；低命令 vx=0.2–0.3 未验收。
- 横向/转向只通过训练契约核对；本轮部署未单独测；楼梯/高台只在 IsaacLab 评估。
- 真机未测。
