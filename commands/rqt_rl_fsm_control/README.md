# rqt_rl_fsm_control — Go2 RL FSM 手柄替代页

没有手柄时，用这个 rqt 页面手动触发 `rl_quadruped_controller` 的 FSM：

```text
PASSIVE（阻尼）→ FIXEDDOWN（趴下）→ FIXEDSTAND（stand_up 翻身站立）→ RL（himloco）
```

它发布 `/control_input`（`control_input_msgs/msg/Inputs`），并订阅控制器新增的
`/rl_quadruped_controller/fsm_state`（`std_msgs/msg/String`，每次状态切换 + 5 Hz 刷新，
transient_local）来安全地等待每一步完成。

## 启动

先按常规方式启动仿真/控制栈（终端 1，例如）：

```bash
source scripts/env.sh
ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
```

另开终端（终端 2）打开本页面：

```bash
source scripts/env.sh
bash scripts/run_rqt_control.sh
# 等价于：ros2 run rqt_gui rqt_gui -s RlFsmControl
```

也可以先开通用 rqt：`ros2 run rqt_gui rqt_gui`，然后在菜单
**Plugins → Robot Control → RL FSM Control** 中添加。

## 页面功能

- **一键翻身站立**：状态驱动的宏，自动按以下顺序发命令并等待状态：
  1. 若当前在 RL → `command=1` 进入 PASSIVE 阻尼；
  2. 进入 PASSIVE 后 → `command=2` 进入 FIXEDDOWN；
  3. FIXEDDOWN 保持 2 s（等 1.8 s dwell）→ `command=2` → FIXEDSTAND 调用 `stand_up` 模型；
  4. 到 FIXEDSTAND 立即释放 command（0），`stand_up` 直立满足门限后自动切回 RL（himloco）。
  - 若点击时已经在 FIXEDSTAND，只提示并等待自动切 RL。
- **阻尼 PASSIVE (1)**：保持 `command=1` 直到状态变成 passive（含等待当前 dwell 结束）。
- **趴下 FIXEDDOWN (2)**：保持 `command=2` 直到状态变成 fixed down，然后释放为 0 保持趴下。
- **进入 RL himloco (3)**：仅在 FIXEDSTAND 时按住 `command=3`，直到状态变成 rl。
- **停止 / 取消宏**：立即停止宏并发布 `command=0` 与零速度（不会改变 FSM 状态，
  在 RL 中保持 RL 但机器人停止移动）。
- **RL 速度指令**：`ly` 前进、`lx` 横向、`rx` 转向，直接发布到 `/control_input`
  （控制映射：x=ly，y=−lx，yaw=−rx；仅在 RL 状态发送；范围保守 ±0.6/±0.4/±0.6）。
  **停止移动** 发零速度。

## 状态反馈

控制器在 `on_activate` / 每次 FSM 切换时发布，并以 5 Hz 刷新：

```text
/rl_quadruped_controller/fsm_state   std_msgs/msg/String
  data: "passive" | "fixed down" | "fixed stand" | "rl"
```

页面顶部的状态条会实时显示当前状态；如果页面一直显示“等待控制器”，
确认 `rl_quadruped_controller` 正在运行、ROS_DOMAIN_ID 与启动 controller 一致。

## 说明与限制

- 这是**手动/辅助**页面；自动摔倒恢复（RL 中检测到摔倒 → PASSIVE 阻尼 → stand_up →
  RL）由控制器 `fall_recovery.*` 实现，不依赖此页面。
- 宏只依赖状态反馈，不读取仿真内部信息；若离开当前状态（比如外部 fall recovery 触发），
  宏可能超时并自动发 command=0 退出；重新点击即可。
- 没有手柄的摇杆连续输入：速度只发一次（controller 会保持该 `control_inputs` 值），
  改变速度重新点“发送移动”，停车点“停止移动”。
- 构建：`scripts/build.sh` 已包含本包（ament_python）；手动构建：
  `colcon build --packages-select rqt_rl_fsm_control --symlink-install`。
