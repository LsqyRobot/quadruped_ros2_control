# rqt_rl_fsm_control — Go2 RL FSM / StandUp Action 页面（v0.0.6）

没有手柄时，用这个 rqt 页面手动调用 **3 状态 FSM**（`PASSIVE / FIXEDDOWN / RL`）和
**模型站立 StandUp Action**。它不包含 FIXEDSTAND、也没有旧的一键 command 宏。

```text
PASSIVE --command 2--> FIXEDDOWN --StandUp Action（等 dwell）--> RL stand_up
       --自动稳定门限--> RL locomotion（主运动模型：当前 walk_natural，可替换）
```

接口：

| 接口 | 说明 |
|---|---|
| `/control_input`（发布） | 统一 `control_input_msgs/msg/Inputs`：`header.stamp` + `command` + body `twist`。`command 1`=PASSIVE，`2`=FIXEDDOWN；RL 下 `twist.linear.x/y`=vx/vy、`twist.angular.z`=rz；`command 3` 不再使用 |
| `/rl_quadruped_controller/stand_up`（Action 客户端） | `control_input_msgs/action/StandUp`（空 Goal；带 feedback/result/cancel） |
| `/rl_quadruped_controller/fsm_state`（订阅） | `std_msgs/String`：`passive` / `fixed down` / `rl`（切换 + 5 Hz，transient_local） |
| `/rl_quadruped_controller/rl_phase`（订阅） | `std_msgs/String`：RL 时 `stand_up` / `locomotion`，非 RL 为空（切换 + 5 Hz，transient_local） |

不需要页面时也可直接调 Action：

```bash
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

## 启动

终端 1 正常启动 RL 控制栈（需 `policy_models.stand`，默认 `stand_up`）：

```bash
source scripts/env.sh
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
```

终端 2 打开页面：

```bash
source scripts/env.sh
bash scripts/run_rqt_control.sh
# 等价于 ros2 run rqt_gui rqt_gui -s RlFsmControl
```

也可以先开 `ros2 run rqt_gui rqt_gui`，再在 **Plugins → Robot Control → RL FSM Control**
添加。`ROS_DOMAIN_ID` 需与 controller 一致（默认 0，`run_rqt_control.sh` 不强制设置）。

## 页面功能

- **调用站立 StandUp Action**（绿色按钮）：发送 `StandUp` goal（空 goal），由 controller 按
  当前状态决定路径：
  - 当前 PASSIVE（无摔倒阻尼）：先安全进入 FIXEDDOWN 等 1.8 s dwell，再 RL stand_up
    （避免对还站着的机器人直接跑 getup 模型）；
  - 当前 FIXEDDOWN：等剩余 dwell → RL stand_up；
  - 当前 RL locomotion：先 PASSIVE 阻尼 0.6 s → RL stand_up；
  - 当前 RL stand_up：goal 被拒绝/abort；
  - 当前 PASSIVE 且摔倒阻尼倒计时中：加入阻尼倒计时 → RL stand_up。
  - Goal 成功后（stand_up 达到 1.8 s 最短 + gate 0.3 s → 自动切 locomotion）result
    `success=true`；页面显示 RL · locomotion 并允许速度。
  - Feedback 约 10 Hz：`phase`（waiting_down / damping / stand_up）、`fsm_state`、`elapsed_sec`、
    `projected_gravity_z`、`joint_error`（stand_up 阶段为实时门限值）。
- **阻尼 PASSIVE (command 1)** / **趴下 FIXEDDOWN (command 2)**：只发一条 command；
  `/control_input` 锁存。进入 PASSIVE/FIXEDDOWN 时 controller 会清 command=0。FIXEDDOWN
  的 dwell 1.8 s 内命令不会生效；要站立用绿色 Action 按钮（不要用 command 3/旧 2-2-3 流程）。
- **停止移动 / 取消站立**：若有进行中的 StandUp goal → `cancel_goal_async()`，controller
  回 PASSIVE 阻尼；同时发 command=0 与零速度。
- **RL locomotion 速度**：标准 body 坐标系：`vx` 前后（+ 前进）、`vy` 左右（+ 左）、`rz` 旋转
  （+ 逆时针/左转）。**仅当** `fsm_state=rl` 且 `rl_phase=locomotion` 且无 action pending 时
  按钮/输入框才启用；发送一次即锁存；**停止移动** 清零。每次发布都填 `header.stamp`
  （`frame_id="base"`）；`vx` 默认 0.50。不是连续摇杆，也没有 deadman/看门狗。
- 顶部状态条同时显示 `fsm_state` 与 `rl_phase`；日志显示 StandUp feedback/result、状态和
  phase 切换。**没有“进入 RL”按钮**：进入 RL 只能由 StandUp Action（稳定后自动）或摔倒
  自动恢复触发。

## 验证（v0.0.6）

- MuJoCo 实机：从 PASSIVE 点击绿色 StandUp 按钮 →
  `PASSIVE → FIXEDDOWN → 1.8 s dwell → RL stand_up → 1.8 s → RL locomotion`，action success，
  页面显示「RL · locomotion 主运动模型（walk_natural）」；截图
  `docs/validation/v0.0.6/rqt_standup_action.png`。
- 独立 probe 验证：StandUp Action from FIXEDDOWN（~1.8 s）、from PASSIVE（~3.7 s）、
  from RL locomotion（先 0.6 s damping）、cancel（回 PASSIVE），以及自动摔倒恢复循环。
- 未逐项点测：`趴下 FIXEDDOWN` 按钮、速度发送/停止按钮、Rqt 侧取消按钮的完整 UI 路径
  （controller 侧 action cancel 已测）；详见 `docs/state_machine/README.md` 与 `todo.md`。

## 说明与限制

- `FIXEDSTAND` 已在 v0.0.6 从 RL controller 删除；`docs/state_machine/README.md` 是当前
  状态机与流程图唯一权威说明。
- StandUp Action 没有超时/自动失败重试：`auto_stand_to_rl: false` 或门限长期不满足时
  goal 会一直处于 stand_up；请显式 cancel 或发 command 1/2（会 abort goal）。
- rqt 无自动化测试；本页仅用 WSLg + Qt 5.15 的 rqt_gui 实测过。
- 构建：`scripts/build.sh` 已包含本包；单独构建：
  `colcon build --symlink-install --packages-select rqt_rl_fsm_control`。
