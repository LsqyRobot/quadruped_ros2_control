# walk_natural — Go2 自然对角小跑（v0.0.8 主运动模型）

当前 `rl_quadruped_controller` 的 `policy_models.rl.folder` 指向本模型，**替换 v0.0.6 起的
`himloco`**。它是用户自己训练的 Go2 行走策略，来自 IsaacLab 3.1.0 任务
`Go2-Walk-Natural-Proprio`；仅在 MuJoCo + 真实部署闭环中验证，不是 IsaacLab 评估复现。

## 来源与产物

| 项目 | 值 |
|---|---|
| 训练任务 | `Go2-Walk-Natural-Proprio`（`Go2WalkNaturalProprioEnvCfg`） |
| 训练文档 | 训练工程 `docs/WALK_NATURAL_V5.md`（2026-12-27）；`logs/rsl_rl/go2_walk_symmetry_proprio/2026-12-27_19-11-46_walk_natural_s1/` |
| 最终训练 checkpoint | `artifacts/checkpoints/walk_natural_proprio/go2_walk_natural_final.pt`<br>SHA-256 `c0aaf617ae356ac2602d0def332bf8b1d03d1df8934713c52a9c83cbca07d2e7`（RSL-RL checkpoint：actor+critic+optimizer，**不是可直接加载的部署文件**） |
| 导出的 TorchScript | `artifacts/checkpoints/walk_natural_proprio/exported/policy.pt`<br>SHA-256 `addd29b5878d9e98deecd4e16006f4ad796a2ca0415527713dd1c9aadd5384b5` → `config/pytorch/walk_natural/walk_natural.pt` |
| 本仓库 ONNX | `onnx/walk_natural/walk_natural.onnx`（由上述 TorchScript 用 `scripts/tools/convert_rl_policy.py --obs-dim 225` 转出，opset 17，单文件 1,127,013 B）<br>SHA-256 `0d24cfc39f7625afcf51e2daca5005f8125433c9c9950ecaf58de411c491d314` |
| 输入 / 输出 | `observations` `[1, 225]` float32 → `actions` `[1, 12]` float32 |

`go2_walk_natural_final.pt` 是训练检查点；部署用的是同目录 `exported/policy.pt`，再转 ONNX。
ONNX 与 TorchScript 用同一随机输入对比 max abs diff ≤ 8.4e-7（Windows IsaacLab env 的
Torch 2.11 + onnxruntime 1.26）。

## 部署契约（与训练 env 对齐）

| 项 | 值 |
|---|---|
| 观测（5 帧 × 45 = **225**） | 每帧 `[ang_vel(3), gravity_vec(3), commands(3), dof_pos_rel(12), dof_vel(12), actions(12)]` |
| 历史 | `history_order: term`，`observations_history: [4,3,2,1,0]`（每 term 连续、oldest→newest）；IsaacLab 3.1 默认 `history_newest_first=false` |
| 无观测项 | 没有 `height_scan`、没有 `base_lin_vel`（训练时移除） |
| 命令 | `velocity_commands` 原始值，无缩放：`[lin_vel_x, lin_vel_y, ang_vel_z]`，范围 ±1.0。v0.0.8 统一 `/control_input`：`twist.linear.x/y/angular.z` = `vx/vy/rz` 直接作为策略命令（无轴翻转）；rqt 的「前后 vx」就是策略的 +x 前进。 |
| 动作 | `JointPositionAction(scale=0.25, use_default_offset=true)`；PPO `clip_actions=null` → **无 action clip**；无 EMA（`action_ema_alpha` 缺省 1.0） |
| 关节顺序 | **per-leg FL, FR, RL, RR**：`FL_hip, FL_thigh, FL_calf, FR_hip, ... RR_calf`，与 `robot_control.yaml` 的 `joints` 相同（映射是恒等）。 |
| 默认姿态 | `[0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 0.8, -1.5]`（per-leg，来自 `UNITREE_GO2_CFG.init_state`） |
| 增益 | `rl_kp=25`、`rl_kd=0.5`（IsaacLab 3.1 Go2 `DCMotorCfg`），torque limits hip/thigh 23.7、calf 45.43 Nm |
| 观测缩放 | `lin_vel_scale=ang_vel_scale=dof_pos_scale=dof_vel_scale=1.0`；`commands_scale=[1,1,1]`；`clip_obs=100` |
| 推理 | ONNX，50 Hz；500 Hz 状态更新 |

### 最容易踩的坑：关节顺序不是 `stand_up` 的 type-major

`stand_up`（getup 任务）在 IsaacLab 里显式设了 `cfg.joint_ordering = "physx"`，其 manifest 是
**joint-type-major**（4 hips → 4 thighs → 4 calves）。
`Go2-Walk-Natural-Proprio` **没有设** `joint_ordering`（env.yaml `joint_ordering: null`），
用 Newton/MJWarp 的默认顺序；训练日志明确打印：

```
[INFO]: Resolved joint names for the action term JointPositionAction:
['FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint', 'FR_hip_joint', 'FR_thigh_joint',
 'FR_calf_joint', 'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
 'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint']
```

所以本 manifest 的 `joint_order` 与 controller 的 `joints` **相同**（per-leg），不是
`stand_up` 的 type-major。第一次部署若照抄 stand_up 的 joint_order，策略会立刻塌掉/倒退；
改成 per-leg 后正常站立行走。以后换模型必须核对训练日志里的 `Resolved joint names`。

## 在本仓库的结果

```bash
source scripts/env.sh
bash scripts/run_rl_pipeline_probe.sh   # 现在 rl=walk_natural，前进命令 vx=0.5 m/s 6 s
```

2026-12-27 实测（WSL2，`unitree_mujoco` Go2，domain 1 / `lo`，ONNX，`rl=walk_natural`）：

- 启动加载：`configured slots: [rl=walk_natural, stand=stand_up]`；`walk_natural.onnx` 1 输入/1 输出。
- `PASSIVE → FIXEDDOWN → StandUp → RL stand_up → RL locomotion`：stand_up 稳定
  `gravity_z=-1.000, joint_error=0.093 rad`；Action success；500 Hz updates / 50 Hz inference。
- 前向命令 `vx=0.5` 的 `rt/sportmodestate` 读数：约 6 s 内 base x 从 -0.03 m 到 +1.29 m
  （约 **0.22 m/s**，训练命令是 0.5 m/s；接近部署实测速度），base z 全程约 0.385–0.394 m，
  无跌倒/恢复；没有 `Fall detected`/inference error。
- 备注：`vx=0.15` 时几乎原地站立（位移 ~1 cm/6 s）；这不是部署故障，本模型在很小命令下
  步幅很小。所以 `rl_pipeline_probe.py` 的前进命令改成了 **0.5 m/s**。 `vx=0.5` 是
  训练命令范围 ±1.0 内的合法命令，不要用 0.15 的速度来验收。
- PyTorch fallback：临时在 `rl` 槽加 `inference_backend: "pytorch"` 后，WSL 的 libtorch
  成功加载 `pytorch/walk_natural/walk_natural.pt`（stand_up 仍走 ONNX），probe 通过、
  StandUp Action success；默认仍是 ONNX。该次没有另测 PyTorch 下的位移。

## 切换/回退

- 默认：`descriptions/unitree/go2_description/config/robot_control.yaml` →
  `policy_models.rl.folder: "walk_natural"`。
- 回退旧模型：把该值改回 `"himloco"`（`himloco` 的 onnx/pytorch/mnn 资产仍保留，同时被
  `rl_inference` 后端测试使用）；FSM/接口不变。
- 重新转换 ONNX：

  ```bash
  python3 scripts/tools/convert_rl_policy.py \
    --input descriptions/unitree/go2_description/config/pytorch/walk_natural/walk_natural.pt \
    --onnx  descriptions/unitree/go2_description/config/onnx/walk_natural/walk_natural.onnx \
    --obs-dim 225 --input-name observations --output-name actions
  ```

## 已知限制

- 只在 MuJoCo/Go2 闭环验证了前向 0.5 m/s；**没有真机、没有 Webots**；横向/转向只通过训练
  契约（原训练评估覆盖）推断，本轮部署未单独测；楼梯/高台在 IsaacLab 评估过，但本仓库
  MuJoCo 场景未测。
- 部署速度 0.22 m/s 低于训练命令 0.5 m/s（MuJoCo 与 IsaacLab/Newton 的接触、执行器与
  观测延迟不完全一致）；未做速度标定/参数调优。
- `himloco` 资产保留为 legacy/fallback；默认 `rl` 已不再指向它。旧文档/验证记录（v0.0.6）
  里的 `rl=himloco` 是历史记录。
