# walk_natural — Go2 自然对角小跑（当前权重：v13，2026-12-29）

当前 `rl_quadruped_controller` 的 `policy_models.rl.folder` 指向本模型。2026-12-29 已将
`rl` 槽的 `walk_natural` 权重**整体替换为最新训练的 v13**（checkpoint iter 11743）；上一版
仓库内的 v11 权重已被覆盖，**不再保留旧文件/旧回退副本**。

## 来源与产物

| 项目 | 值 |
|---|---|
| 训练任务 | `Go2-Walk-Natural-Proprio`（`Go2WalkNaturalProprioEnvCfg`，IsaacLab 3.1.0） |
| 训练运行 | `logs/rsl_rl/go2_walk_symmetry_proprio/2026-12-28_23-04-28_walk_natural_v13_s1`（v13；继续自 v12，250 iter，seed 105） |
| 最终训练 checkpoint | `artifacts/checkpoints/walk_natural_proprio/go2_walk_natural_final.pt`<br>iter **11743**，6,758,743 B<br>SHA-256 `23108644ae8da33b79b5bfe3426682d34439164153fba3216e6dbac37142afb1`（RSL-RL checkpoint：actor+critic+optimizer，**不是可直接加载的部署文件**） |
| 导出的 TorchScript | `artifacts/checkpoints/walk_natural_proprio/exported/policy.pt` → `config/pytorch/walk_natural/walk_natural.pt`<br>1,139,158 B，SHA-256 `92538cb337132ad12e68975cbd40f021150126b3868d881c2cddee82059a8cb2` |
| 本仓库 ONNX | `config/onnx/walk_natural/walk_natural.onnx`<br>1,127,013 B，SHA-256 `e2c17d17495aae1641ebbead6eb9abb32416503fa34eda4fa367f644b5886193`（单文件，opset 17） |
| 输入 / 输出 | `observations` `[1, 225]` float32 → `actions` `[1, 12]` float32 |

权重对应关系已逐项核对：

- `exported/policy.pt` 的 8 个 actor 张量与 `go2_walk_natural_final.pt` 的 `actor_state_dict`
  **完全一致**（max abs diff = 0）；说明导出的就是当前 v13 final。
- 本仓库 ONNX 由上述 TorchScript 用
  `python3 scripts/tools/convert_rl_policy.py --obs-dim 225 --input-name observations --output-name actions`
  转出；随机观测（±5 范围、32 组）TorchScript vs ONNX **max abs diff = 3.05e-5**（参考输出
  abs max 46.96，约 6.5e-7 相对误差），零观测 max diff = 3.58e-7。
- 之前仓库里的 v11 权重（checkpoint iter 11195，TorchScript `aecf45…`，ONNX `d0900c0a…`）
  已被覆盖；没有保留旧模型副本。`himloco` 是更早的独立 legacy/后端测试资产，不是
  `walk_natural` 的回退版本，也不在默认 `rl` 槽。

## v13 训练摘要

- v11 的步态（摆足离地 8 cm、swing/stance 0.23/0.25 s、前大腿偏置等）保留；v13 针对
  **后大腿摆幅过大**做两轮姿态约束：
  - v12（seed 104、300 iter，从 v11）：新增 `rear_thigh_posture_penalty`，RL/RR thigh weight
    −0.8、target offset 0.05 rad。
  - v13（seed 105、250 iter，从 v12 `model_11494.pt`）：weight **−2.0**、target offset **0.03 rad**。
- 最终 checkpoint = v13 `model_11743.pt`；训练日志 `artifacts/logs/train_walk_natural_v13_s1.log`。
- **观测/动作契约没有变化**（225 维、5 帧 term-major；action_scale=0.25；per-leg 关节顺序；
  kp=25/kd=0.5；无 action clip/EMA）。
- IsaacLab 平地严格评估（`flat_v13_s1/summary.md`，384 env × 20 s，vx=0.5）：
  - 存活/跟踪 **100% / 100%**；实际速度 **0.511 m/s**（v11 0.432）。
  - 后大腿峰峰值 **32.93° / 33.29°**（v11 57.57° / 58.52°，**−43%**），相对默认均值
    0.62° / 0.51°（v11 4.29° / 4.11°）。
  - 前大腿峰峰值 22.92° / 23.30°；髋角度峰峰值 5.14° / 5.15°；髋内收均值 1.8°；
    摆足离地 5.53 cm；步态周期 2.51 Hz。
  - 12 场景复杂地形：平均存活/跟踪 **99.935% / 99.935%**，实际速度 0.511 m/s；后大腿峰峰值
    37.78° / 37.78°；上楼梯 row4/6 存活与抬升 100%。
- 训练说明见 IsaacLab 工程 `docs/WALK_NATURAL_V13.md`（及 v11/v10/v8 前代记录）。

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

## 当前仓库内的部署验证（v13，2026-12-29）

- **MuJoCo：通过**。PASSIVE→FIXEDDOWN→StandUp→RL stand_up→locomotion 成功
  （500 Hz updates / 50 Hz inference）。`rt/sportmodestate` 只读探针：`vx=0.5` 6 s base x
  **+2.018 m（约 0.336 m/s）**、y +0.193 m、z 0.400→0.399 m、无跌倒/inference error。
  v0.0.10 时间源重构后的 wall 回归同样通过（1.999 m，stats 500/50/50 Hz wall）。
  比 v11 部署的 0.917 m/6 s 明显更快；也仍低于 IsaacLab 评估的 0.511 m/s。
- **Webots：通过（walk 8 s smoke，默认 sim time）**。`run_webots_smoke.sh` 的 StandUp 成功，
  `vx=0.5` 8 s 后 body_x **1.523 m**、dist 1.523 m，松杆后仍 `rl/locomotion`；start odometer
  `(-0.597,-0.337,0.336)` → end `(-1.989,-0.955,0.336)`。v0.0.10 默认 `/clock` 仿真时间：
  `Time source: simulation`、stats **500/50/50 Hz sim**；墙钟回退（`WEBOTS_USE_SIM_TIME=false`）
  PASS，body_x 1.598 m、updates≈382–413 Hz wall、sampled/inference≈50 Hz。低命令探索（切换
  sim time 前 wall）：vx=0.4 为 0.737 m/6 s，vx=0.3 为 0.125 m/6 s，**vx=0.2 为 −0.306 m/6 s
  （后退）**；低命令未验收（未在 sim time 下复测），当前用 vx=0.5 验收/演示。
- **PS5 控制视频**（StandUp→行走→FIXEDDOWN→再次 StandUp，L2+X / 左摇杆由脚本注入 PS5 node）：
  [docs/validation/v0.0.10/README.md](../../../../../../docs/validation/v0.0.10/README.md)。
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

- MuJoCo 前进 0.5 命令实测约 0.336 m/s，低于 IsaacLab 评估的 0.511 m/s；接触、执行器、
  观测延迟不一致，未做速度标定。
- Webots 用 **8 s wall** walk 窗口验收（sim time 下约 6 s 仿真时间；默认 sim time 1.523 m，
  wall 回退 1.598 m）；低命令 vx=0.2 仍会后退（vx=0.3/0.4 位移也明显小于 0.5），低命令数值是
  切换 sim time 前 wall 测得、未在 sim time 下复测，未验收，暂用 vx=0.5。
- 横向/转向只通过训练契约核对；本轮部署未单独测；楼梯/高台只在 IsaacLab 评估。
- 真机未测。
