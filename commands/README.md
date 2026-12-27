# 控制输入与交互（commands）

本目录放**控制器外部**的命令输入/交互工具；它们通过 ROS2 topic 或 Action 与 controller
通信，**不**直接访问硬件（controller ↔ hardware 走 ros2_control interface，见
[../hardwares/README.md](../hardwares/README.md)）。

## 目录

| 目录 | 内容 |
|---|---|
| [control_input_msgs](control_input_msgs/) | `msg/Inputs.msg`（command + lx/ly/rx）与 `action/StandUp.action`（RL 站立 Action 接口） |
| [rqt_rl_fsm_control](rqt_rl_fsm_control/README.md) | 无手柄 rqt 页面（Action 版）：StandUp Action、阻尼、趴下、取消、速度；订阅 `fsm_state`/`rl_phase` |
| [keyboard_input](keyboard_input/README.md) | guide 键盘节点：发 `/control_input`；**只用于 guide，RL 不使用** |
| [joystick_input](joystick_input/README.md) | 手柄输入节点（通用 `/control_input`；当前未验收） |
| [unitree_joystick_input](unitree_joystick_input/README.md) | Unitree 无线遥控器 → ROS；当前未验收 |

## 两条主线

### 1. `/control_input`（command + 速度）

- 消息：`control_input_msgs/msg/Inputs`；字段 `command` 与 `lx/ly/rx`（launch/rqt/keyboard
  等节点发布）。
- guide：command 驱动其 FSM（`1`→PASSIVE、`2`→FIXEDDOWN、`4`→TROTTING 等，详见
  [../docs/quickstart.md](../docs/quickstart.md) §4）。
- RL：command 只用于 `1`→PASSIVE、`2`→FIXEDDOWN（`3` 不使用）；**进入 RL 必须用下面
  StandUp Action 或摔倒恢复**。`RL locomotion` 下的 `lx/ly/rx` 由 RL 控制器消费。
- `/control_input` 值会被 controller 锁存；`PASSIVE/FIXEDDOWN` 会清 command=0；RL 速度锁存
  无 deadman（见 [../todo.md](../todo.md)）。

### 2. StandUp Action（RL 进入站立）

- `control_input_msgs/action/StandUp`，action `/rl_quadruped_controller/stand_up`；
  空 Goal；feedback（phase/fsm_state/elapsed/gz/joint_error）、result（success/message）、
  cancel；约 10 Hz。支持 rqt 的绿色按钮或 CLI：

```bash
ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp "{}" --feedback
```

各状态下的路由、安全路线、abort/cancel 规则见
[../docs/state_machine/README.md](../docs/state_machine/README.md)。

## 反馈与状态话题（输出/观测）

| 话题 | 发布者 | 用途 |
|---|---|---|
| `/rl_quadruped_controller/fsm_state` | RL controller | `passive` / `fixed down` / `rl`（transient_local + 5 Hz） |
| `/rl_quadruped_controller/rl_phase` | RL controller | `stand_up` / `locomotion`，非 RL 为空 |
| `/joint_states` | joint_state_broadcaster | 关节状态输出（name 数组顺序不保证） |
| `/imu_sensor_broadcaster/imu` | imu_sensor_broadcaster | IMU 输出 |
| `/control_input` | rqt / 键盘 / 手柄 | 控制器外部输入 |

这些话题是交互/观测接口；**controller 的反馈来自 hardware state interface，不是这些话题**。
硬件/通信详见 [../hardwares/README.md](../hardwares/README.md)；状态机见
[../docs/state_machine/README.md](../docs/state_machine/README.md)；rqt 细节见
[rqt_rl_fsm_control/README.md](rqt_rl_fsm_control/README.md)。
