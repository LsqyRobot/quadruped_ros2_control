# 控制输入与交互（commands）

本目录放**控制器外部**的命令输入/交互工具；它们通过 ROS2 topic 或 Action 与 controller
通信，**不**直接访问硬件（controller ↔ hardware 走 ros2_control interface，见
[../hardwares/README.md](../hardwares/README.md)）。

## 目录

| 目录 | 内容 |
|---|---|
| [control_input_msgs](control_input_msgs/) | `msg/Inputs.msg`（**header + command + body Twist**）与 `action/StandUp.action`（RL 站立 Action 接口） |
| [rqt_rl_fsm_control](rqt_rl_fsm_control/README.md) | 无手柄 rqt 页面（Action 版）：StandUp Action、阻尼、趴下、取消、速度；订阅 `fsm_state`/`rl_phase` |
| [keyboard_input](keyboard_input/README.md) | guide 键盘节点：发 `/control_input`；**只用于 guide，RL 不使用** |
| [joystick_input](joystick_input/README.md) | 手柄输入节点（通用 `/control_input`；当前未验收） |
| [unitree_joystick_input](unitree_joystick_input/README.md) | Unitree 无线遥控器 → ROS；当前未验收 |
| [PS5 DualSense 手柄（joystick）](../docs/joystick/ps5_joystick_contol.md) | 一键 `bash scripts/run_ps5_joystick.sh`；**L2+X 状态相关**：PASSIVE/FIXEDDOWN→StandUp，RL→FIXEDDOWN 趴下；摇杆 vx/vy/rz |

## 统一输入消息：`/control_input`

v0.0.8 起所有控制器/生产者统一使用 `control_input_msgs/msg/Inputs`：

```text
std_msgs/Header header      # header.stamp = 命令时间戳；header.frame_id = "base"（body frame）
uint8 command               # FSM 状态号（各控制器自行解释）
geometry_msgs/Twist twist   # 标准 body 坐标系（REP-103：x 前、y 左、z 上）
```

| Twist 字段 | 名称 | 含义 / 正方向 | 使用方 |
|---|---|---|---|
| `twist.linear.x` | **vx** | 前后：`+` 前进，`-` 后退 [m/s] | RL（walk_natural 观测）、guide TROTTING / BALANCETEST / SWINGTEST、OCS2 |
| `twist.linear.y` | **vy** | 左右：`+` 左，`-` 右 [m/s] | 同上 |
| `twist.linear.z` | **vz** | 上下：`+` 上（guide debug 高度 target / OCS2 第 4 个目标；**RL 忽略**） | guide BALANCETEST / SWINGTEST / FREESTAND、OCS2 |
| `twist.angular.x` | roll | 只用于 guide **FreeStand debug** 的 roll target，不是速度 | guide FreeStand |
| `twist.angular.y` | pitch | 只用于 guide **FreeStand debug** 的 pitch target，不是速度 | guide FreeStand |
| `twist.angular.z` | **rz** | 旋转：`+` 逆时针/左转，`-` 顺时针/右转 [rad/s] | RL（walk_natural 观测）、guide TROTTING / BALANCETEST / FREESTAND、OCS2 |

- **不再有 `lx/ly/rx/ry` 字段，也没有 `x=ly, y=-lx, yaw=-rx` 的轴翻转映射**。RL 的主运动模型
  `commands` 观测直接取 `[twist.linear.x, twist.linear.y, twist.angular.z]` = `[vx, vy, rz]`，
  与 `Go2-Walk-Natural-Proprio` 的训练约定（x 前、y 左、yaw 逆时针）一致。
- 所有发布者都填 `header.stamp`（rqt、keyboard、joystick、unitree joystick、probe、harness）；
  `header.frame_id = "base"` 表示 body frame。controller 锁存最新整条消息（含 header），
  **当前没有按时间戳做 stale timeout/看门狗**；时间戳保留用于记录、排序和后续超时功能。
- `command` 语义不变：RL 用 `1`=PASSIVE、`2`=FIXEDDOWN，`0/3` 等保持 RL，进入 RL 仍必须靠
  StandUp Action 或摔倒恢复；guide 使用 `1..10` 的 guide FSM 映射（见
  [../docs/quickstart.md](../docs/quickstart.md) §4）。command 与 twist 在同一条消息里，
  切换状态与速度指令带同一个时间戳。
- 进入 PASSIVE/FIXEDDOWN、或开始 RL stand_up 前，controller 会清 `command=0` 并清空 twist
  （`vx/vy/vz/angular.x/angular.y/rz` 全 0），避免旧速度在切换后立即生效。RL locomotion
  的速度仍锁存（无 deadman；停车点停止）。

### 生产者映射

| 生产者 | 映射 |
|---|---|
| **rqt**（`rqt_rl_fsm_control`） | 三个输入框：`前后 vx`、`左右 vy`、`旋转 rz`（默认 `vx=0.50`）；每次发布都写 `header.stamp`。只在 RL locomotion 且无 pending Action 时发送 |
| **keyboard_input**（guide） | `W/S` → `vx`，`A/D` → `vy`（A 左 +，D 右 -），`J/L` → `rz`（J 左/CCW +，L 右/CW -），`I/K` → `vz`；为保持 guide FreeStand debug，W/S 同时写 `angular.y`（pitch），A/D 同时写 `angular.x`（roll）。空格：command=0 + twist 清零 |
| **joystick_input**（Logitech F310） | `axes[1]`→vx，`axes[0]`→vy，`axes[3]`→rz，`axes[4]`→vz；同样的轴复制到 FreeStand 的 `angular.y/angular.x` |
| **unitree_joystick_input** | 无线遥控 `ly`→vx，`-lx`→vy，`-rx`→rz，`ry`→vz；原有的 FreeStand roll/pitch 语义用 `angular.x/y` 保留 |
| **rl_pipeline_probe / tests** | 直接发统一字段；RL probe 前进用 `vx=0.5`、`vy=0`、`rz=0`，持续 6 s |

> 历史文档 `docs/validation/v0.0.6/` 里的 `lx/ly/rx` 是 v0.0.6 旧消息的记录；当前工作树使用
> 上面的统一消息。旧字段 `lx/ly/rx/ry` 已被删除。

## 两条主线

### 1. `/control_input`（command + 速度）

- 消息：`control_input_msgs/msg/Inputs`；字段 `header` + `command` + `twist`（rqt/keyboard/
  joystick/probe 等节点发布）。
- guide：command 驱动其 FSM（`1`→PASSIVE、`2`→FIXEDSTAND、`4`→TROTTING 等，详见
  [../docs/quickstart.md](../docs/quickstart.md) §4）；Twist 轴按上表映射到 guide 各 debug/速度状态。
- RL：command 只用于 `1`→PASSIVE、`2`→FIXEDDOWN（`3` 不使用）；**进入 RL 必须用下面
  StandUp Action 或摔倒恢复**。`RL locomotion` 的 `twist`（vx/vy/rz）由 RL 控制器消费；
  `linear.z`/`angular.x`/`angular.y` 被忽略。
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

### 3. PS5 DualSense 手柄（Windows → WSL，v0.0.8）

电脑上插着 PS5 DualSense（Windows USB `VID_054C&PID_0CE6`）；WSL2 看不到它的 `/dev/input`，
所以走 **Windows HID 桥 → UDP → WSL ROS2 node**。完整说明见
[docs/joystick/ps5_joystick_contol.md](../docs/joystick/ps5_joystick_contol.md)。

```text
左摇杆 上/下 -> vx 前后      左摇杆 左/右 -> vy 左右
右摇杆 左/右 -> rz 旋转
L2 + Cross(X) -> 站立/趴下共用（按 fsm_state）：
                 PASSIVE / FIXEDDOWN -> StandUp Action 站立（同 rqt 绿色按钮）
                 RL（站立/行走/stand_up）-> FIXEDDOWN 趴下 / command=2
L2 + Circle(O) -> PASSIVE 阻尼 / command=1
L2 + Square    -> FIXEDDOWN / command=2（显式趴下）
L2 + Triangle  -> 取消正在进行的 StandUp goal
```

**推荐一条命令**：`source scripts/env.sh && bash scripts/run_ps5_joystick.sh` —— 自动检测/启动
Go2 RL 栈（MuJoCo+walk_natural+stand_up）、Windows DualSense HID bridge（WSL interop）和 WSL
node；Ctrl+C 一起清理。已有 RL 栈加 `--no-stack`，不自动起桥加 `--no-bridge`，带 RViz 加
`--rviz`，其它 node 参数可直接追加。手动分步方式（3 个终端）：
`bash scripts/run_ps5_control.sh` + Windows `scripts\run_ps5_bridge_windows.cmd`（或
`python \\wsl.localhost\...\scripts\ps5_bridge_windows.py`）。默认 UDP 39876、
deadzone 0.25、vx/vy/rz 最大 0.60/0.40/0.60；松开摇杆或 UDP 超时 0.35 s 清零 twist。
L2+X 是边沿触发（按住不重复发），摇杆映射直接使用标准 body 帧（vx/vy/rz）并发布统一
`Header+command+Twist`。L2+X 是**状态相关**的站立/趴下键（node 订阅 `fsm_state`/`rl_phase`；
PASSIVE/FIXEDDOWN→StandUp、RL→FIXEDDOWN；状态未到会 ignore+warning；FIXEDDOWN 也算趴下态，
再按会起立）。详见 docs/joystick/ps5_joystick_contol.md。

## 反馈与状态话题（输出/观测）

| 话题 | 发布者 | 用途 |
|---|---|---|
| `/rl_quadruped_controller/fsm_state` | RL controller | `passive` / `fixed down` / `rl`（transient_local + 5 Hz） |
| `/rl_quadruped_controller/rl_phase` | RL controller | `stand_up` / `locomotion`，非 RL 为空 |
| `/joint_states` | joint_state_broadcaster | 关节状态输出（name 数组顺序不保证） |
| `/imu_sensor_broadcaster/imu` | imu_sensor_broadcaster | IMU 输出 |
| `/control_input` | rqt / 键盘 / 手柄 | 控制器外部输入（统一 header+command+twist） |

这些话题是交互/观测接口；**controller 的反馈来自 hardware state interface，不是这些话题**。
硬件/通信详见 [../hardwares/README.md](../hardwares/README.md)；状态机见
[../docs/state_machine/README.md](../docs/state_machine/README.md)；rqt 细节见
[rqt_rl_fsm_control/README.md](rqt_rl_fsm_control/README.md)。
