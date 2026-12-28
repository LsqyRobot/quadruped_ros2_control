# v0.0.10 验证记录 — Webots R2025a + walk_natural v13 + 仿真时间 + PS5 控制演示

- 日期：2026-12-29（Asia/Shanghai）
- 分支：`v0.0.10`
- 环境：WSL2 Ubuntu 22.04 + ROS2 Humble + Webots R2025a（WSLg，Intel UHD 770 / D3D12）
- 模型：`walk_natural` **v13**（final checkpoint iter 11743，SHA-256 `23108644…`；
  ONNX SHA-256 `e2c17d17…`；旧 walk_natural 权重已覆盖、不保留）
- 文档入口：[docs/webots.md](../../webots.md) · [模型 README](../../../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)

## 视频

[![Webots R2025a 下 PS5 控制 Go2：StandUp → 行走 → 趴下 → 再起立（GIF 预览）](webots_ps5_control_preview.gif)](webots_ps5_control_demo.mp4)

▶ [完整视频 MP4（27.9 s · 1280×746 · 10 fps · 721 KB）](webots_ps5_control_demo.mp4)
· [GIF 预览（800×466 · 8 fps · 3.8 MB）](webots_ps5_control_preview.gif)
· [分镜 contact sheet](webots_ps5_control_contact_sheet.jpg)

> 录制说明：视频是在 v0.0.10 切换默认时间源**之前**（wall 模式）录制的 v13 演示；切换后默认
> `use_sim_time:=true`，同一 PS5 控制流程在 sim time 下复测通过（见下文），视频未重录。

## 视频内容

演示走的是完整 PS5 控制路径：**WSL PS5 node → UDP 输入 → `/control_input` + StandUp Action**。
按键/摇杆状态由脚本向 PS5 node 的 UDP 端口注入（不是物理手按手柄）；`run_ps5_joystick.sh
--webots --no-bridge` 起 Webots GUI + PS5 node（3 controllers active、Go2 可见）。

1. 初始 `PASSIVE`（Go2 倒地，相机 `follow "go2"` 可见）
2. **PS5 L2+X** → StandUp Action（PASSIVE → FIXEDDOWN dwell → RL stand_up → locomotion）
3. **左摇杆向前**（`ly=0.875` → `vx≈0.5 m/s`）持续 8.5 s → 松杆回零
4. **再按 L2+X**（RL 状态）→ `FIXEDDOWN` 趴下
5. **再按 L2+X**（FIXEDDOWN 状态）→ 再次 StandUp 成功 → RL locomotion

录制：Windows 侧对 Webots 窗口 `PrintWindow` 抓帧（10 fps），ffmpeg 编码 H.264；字幕为
英文（DejaVu Sans），GIF 由 MP4 转出。

## 同步的结果（v13 + 仿真时间选择）

- **Webots 默认仿真时间 smoke（2026-12-29）**：`run_webots_smoke.sh`（walk 窗口 8 s **墙钟**）
  **PASS**。StandUp `SUCCEEDED`；`vx=0.5` 8 s：`body_x=1.523 m`、`dist=1.523 m`（IMU yaw 投影
  odometer），松杆零指令后仍 `fsm_state=rl / rl_phase=locomotion`。起点 odometer
  `(-0.597, -0.337, 0.336)` → 终点 `(-1.989, -0.955, 0.336)`。日志
  `Time source: simulation (controller_manager use_sim_time=true)`；策略统计
  **updates=500.0–500.5 Hz / sampled=50.0–50.5 Hz / inference=50.0 Hz（按仿真秒）**。
- **Webots 墙钟回退 smoke**（`WEBOTS_USE_SIM_TIME=false`）：**PASS**，`Time source: wall
  (controller_manager use_sim_time=false)`，`body_x=1.598 m`；updates≈382–413 Hz wall、
  sampled≈50.0 Hz wall、inference≈50.0 Hz wall。切换时间源前同一 v13 wall smoke 为 1.677 m；
  差距来自 8 s 墙钟窗口在 sim time 下只有约 6 s 仿真时间及采样节拍变化，不是加载/物理回归。
- **Webots + PS5 L2+X（默认 sim time）**：`run_ps5_joystick.sh --webots --no-bridge`，合成 UDP
  输入 L2+X / L2+O；PASSIVE → StandUp → RL locomotion → L2+X → FIXEDDOWN → L2+X → 再次
  StandUp → RL locomotion → L2+O → PASSIVE，**全通过**（stack log `Time source: simulation`，
  `StandUp action succeeded` ×2；node 日志 `elapsed` 为仿真秒）。
- **MuJoCo wall 默认**（`use_sim_time=false`）：StandUp 成功；`vx=0.5` 6 s：`body_x=1.999 m`
  （约 0.333 m/s）、`y +0.139 m`、`z 0.400→0.400 m`、无跌倒（`rt/sportmodestate` 只读探针）；
  `Time source: wall`；stats 500/50/50 Hz（wall）。此前 v13 同探针曾测得 2.018 m（约为运行方差）。
- **IsaacLab v13 评估**（IsaacLab 工程 `docs/WALK_NATURAL_V13.md`；未受本次时间源改动影响）：
  平地 384 env × 20 s 存活/跟踪 **100% / 100%**、实际速度 **0.511 m/s**；后大腿峰峰值
  **32.93° / 33.29°**（v11 为 57.57° / 58.52°，**−43%**）；髋内收 1.8°；摆足离地 5.53 cm；
  全地形（12 场景）平均存活 99.935%。
- **检查**：静态 20 passed；`colcon test --packages-select rl_quadruped_controller` 45 tests /
  0 fail；Markdown 链接 0 missing；`git diff --check` 通过。

## 仿真时间选择（v0.0.10）

- **launch 参数 `use_sim_time`**：**Webots 默认 `true`**（仿真时间）；**MuJoCo 默认 `false`**
  （墙钟；MuJoCo bridge 不提供 `/clock`，传 `true` 需要外部时钟源）。
- **Webots 默认路径**：`webots.launch.py` 在运行时 world 末尾追加 `Ros2Supervisor`，启动
  `webots_ros2_driver/ros2_supervisor.py`（namespace `Ros2Supervisor`，remap
  `/Ros2Supervisor/clock`→`/clock`，`WEBOTS_CONTROLLER_URL=ipc://1234/Ros2Supervisor`），并给
  driver 传 `use_sim_time:=true`；controller_manager 随 driver node options 得到
  `use_sim_time=true`。`webots_ros2_control::Ros2Control::step()` 本来就用 `wb_robot_get_time()`
  决定 500 Hz 控制更新；现在传给 controller 的 `time` 也是仿真时间。
- **控制器实现**：`PolicyState` 的 50 Hz 采样改由 controller update 的仿真时间戳驱动（500 Hz
  tick 上每 20 ms 一个样本，累计周期保持平均 50 Hz）；移除了墙钟 sampler 线程，只保留 inference
  worker；`RlQuadrupedController` 的 StandUp feedback 间隔/`elapsed_sec` 用 `rclcpp::Time`。
  FIXEDDOWN dwell、stand gate、fall recovery 原本按 500 Hz tick 数计，因此随仿真时间缩放。
- **墙钟回退**：`bash scripts/run_webots.sh use_sim_time:=false`（不追加 Ros2Supervisor、不订阅
  `/clock`）；`WEBOTS_USE_SIM_TIME=false bash scripts/run_webots_smoke.sh`；
  `WEBOTS_USE_SIM_TIME=false bash scripts/run_ps5_joystick.sh --webots`。直接 launch 时用
  `ros2 launch webots_quadruped_hardware webots.launch.py use_sim_time:=false`。
- **仍用墙钟的工具**：PS5 node 的 UDP 0.35 s 输入超时/摇杆采样、`webots_control_probe.py` 的
  等待/8 s 按键窗口、smoke 的超时；controller 的时序则跟随 controller 时间。
  `run_webots_smoke.sh` 的 8 s 是 wall 秒，因此 sim time 下实际前进约 6 s 仿真时间。
- **ISAAC Sim**：本仓库未包含 Isaac Sim launch；约定接入时默认 `use_sim_time:=true`（仿真时钟）。

## 限制 / 未验收

- v13 低命令（vx=0.4/0.3/0.2，各 6 s）在切换 sim time **之前、按 wall 模式**测得：
  body_x=0.737/0.125/−0.306 m；**尚未在 sim time 下复测，也未单独验收**；当前 smoke/演示使用
  **vx=0.5**。
- 时间源切换后**未复测**：`mode:=fast`、fall recovery、随机摔倒、StandUp cancel、长时稳定、
  `unitree_guide_controller` 在 sim time 下的行为；PS5 node/探针仍墙钟。
- Webots 的其余未验收项：`vy`/`rz`、随机摔倒、长时稳定；Webots 实时倍率仍约 0.7–0.8×
  （仿真时间不改实时倍率）；MuJoCo 部署速度低于 IsaacLab 评估（0.511 m/s），未做速度标定。
- 仿真、合成 UDP 输入，不是物理手柄/真机验收。
- 记录时段 WSL2 FastDDS 发现偶尔卡住（spawner 等 `/controller_manager` 超时、旧 Action
  endpoint 残留；清理/等待后重试成功，与模型无关），遇到时按 docs/troubleshooting 清理/重试。
