# v0.0.5 验证记录 — Go2 翻身站立（stand_up）部署演示

> **历史记录（v0.0.5）**：本文描述 v0.0.5 的旧 4 状态设计（含 `FIXEDSTAND` 与旧 rqt 一键宏）。
> v0.0.6 已按用户要求删除 FIXEDSTAND，改为 **3 状态 FSM（PASSIVE / FIXEDDOWN / RL）+ StandUp
> Action + RL 内部 stand_up → locomotion phase**；当前状态机与图见
> [docs/state_machine/README.md](../../state_machine/README.md)，当前实测见
> [docs/validation/v0.0.6/README.md](../v0.0.6/README.md)。本页的文字记录保留；视频/旧截图
> 已按“工作树不保留历史媒体”的约定移除（git 历史 `06b0906` 可取，见下）。


- 日期：2026-12-26（Asia/Shanghai）
- 分支/提交：`v0.0.5`，演示时 HEAD `f101adb210cda6fcb6d9cffa21682f6042d6739b`
  （`Deploy Go2 getup stand_up policy with joint remap and automatic himloco handoff`）
- 环境：WSL2 Ubuntu 22.04 + ROS2 Humble + MuJoCo 4.2.0 + unitree_mujoco（WSLg 窗口）
  + `rl_quadruped_controller`（默认 ONNX backend）

## 演示视频（历史媒体已移除）

> 为保持仓库不保留历史视频/图片，v0.0.5 的以下媒体已从工作树移除；需要时用 git 历史
> 提交 `06b0906`（清理前最后包含它们的提交）找回，例如：
>
> ```bash
> git show 06b0906:docs/validation/v0.0.5/go2_getup_standup_demo.mp4 > /tmp/go2_getup_standup_demo.mp4
> git show 06b0906:docs/validation/v0.0.5/go2_getup_standup_contact_sheet.jpg > /tmp/go2_getup_standup_contact_sheet.jpg
> git show 06b0906:docs/validation/v0.0.5/rqt_rl_fsm_control.png > /tmp/rqt_rl_fsm_control.png
> ```
>
> 当时规格：`go2_getup_standup_demo.mp4` 1782×1056、12.43 fps、12.87 s、约 1.4 MB；
> `go2_getup_standup_contact_sheet.jpg` 每 0.5 s 一帧的 5×5 contact sheet。视频是 WSLg 上
> MuJoCo GUI 窗口的实际录屏（Windows 侧窗口抓取），不是只画曲线/示意。画面从 fixed down
> 后趴地开始；随后 stand_up 翻身起立；自动切到 RL（himloco）后收到 `ly=0.15` 的前进指令
> 并行走。

## 本次 FSM 时序（controller 日志）

默认 `robot_control.yaml`：`stand=stand_up`（ONNX，`config/onnx/stand_up/policy.onnx`），
`rl=himloco`（ONNX），`inference_backend=onnx`；`down` 未配置（FixedDown=旧 PD）。

| 事件 | 相对配置完成 | 日志 |
|---|---:|---|
| controller configured / models loaded | +0.00 s | `configured slots: [rl=himloco, stand=stand_up]`；两个 `.onnx` 均 loaded |
| passive → fixed down | +0.34 s | `Switched from passive to fixed down` |
| fixed down → fixed stand | +3.09 s | `Switched from fixed down to fixed stand`（stand_up PolicyState 启动） |
| fixed stand → RL (himloco) | +4.90 s | `Switched from fixed stand to rl`（自动交接；此时 dwell 1.8 s 已结束且直立/默认姿态门限满足） |
| RL 推理统计 | +6.9 s … | 500 Hz updates，≈50 Hz sampling/inference，300 次推理，`backend=onnx` |

- 固定 down 后关节平均误差约 0.6 rad、`gravity z≈−0.996`；stand_up 起立后约 0.09 rad、
  `gravity z≈−1.0`（监控 `/imu_sensor_broadcaster/imu` 与 `/joint_states`）。
- 自动交接条件（`stand_up/config.yaml`）：1.8 s dwell + `gravity_z ≤ −0.90` +
  mean `|q−q_default| ≤ 0.35 rad` 连续 0.30 s；command 1/2/3 仍可覆盖。
- 训练侧/控制器侧关节顺序 remap：见
  [controllers/rl_quadruped_controller/README.md](../../../controllers/rl_quadruped_controller/README.md)
  与 [stand_up/config.yaml](../../../descriptions/unitree/go2_description/config/onnx/stand_up/config.yaml)。

## 自动化检查（本次部署提交）

- Build 10 packages 成功（无 warning）
- colcon：43 tests / 0 failures（gtest cases 36：model_manager 7、observation 6、
  policy_state 3、rl_inference 20）
- 静态 pytest：17 passed
- getup TorchScript vs ONNX：max abs diff ≈4.8e-7；ONNX 与 PyTorch（pytorch/类型目录）
  两个 backend 的默认 probe 均先加载 `stand_up` 再自动切 `himloco` 通过

## 无手柄 rqt 控制页（v0.0.5 追加）

> 旧 rqt 截图已从工作树移除；git 历史 `06b0906` 可取：
> `git show 06b0906:docs/validation/v0.0.5/rqt_rl_fsm_control.png > /tmp/rqt_rl_fsm_control.png`。

- 启动：`bash scripts/run_rqt_control.sh`（终端 1 保持 RL bringup）；等价于
  `ros2 run rqt_gui rqt_gui -s RlFsmControl`；或 rqt 菜单 Plugins → Robot Control → RL FSM Control。
- 页面：**一键翻身站立**、阻尼 PASSIVE(1)、趴下 FIXEDDOWN(2)、进入 RL(3)、停止/取消宏，
  以及 RL 速度 ly/lx/rx 的发送/停止；发布 `/control_input`。
- 控制器新增 `/rl_quadruped_controller/fsm_state`（std_msgs/String：
  passive / fixed down / fixed stand / rl；on_activate + 切换 + 5Hz，transient_local）。
- 实机验证（MuJoCo，默认 fall_recovery 开启）：页面显示 PASSIVE → 鼠标点击「一键翻身站立」
  → 日志 `Switched from passive to fixed down` → `... fixed stand` → `... rl`（fixed down
  暂留 2.0 s 等 dwell，stand→RL 在 1.80 s 后由既有自动交接触发）；页面状态同步为
  「RL · himloco 行走」，日志显示宏成功。截图即该时刻。
- 其余单按钮（阻尼/趴下/进入 RL/速度）与手柄连续输入尚未逐项实机点测；
  详见 `commands/rqt_rl_fsm_control/README.md`。

## 已知问题 / 风险

当前摔倒恢复与 rqt 手动页**已实现但未全面验收**的条目（真实物理摔倒未测、检测量单薄、
失败无重试上限、速度 latched 无看门狗、rqt 仅一键站立逐项点测等）统一记录在
[todo.md 的“已知问题 / 风险记录”](../../../todo.md)。
请勿把演示通过等同于安全验收。

## 边界

- 本次演示（原视频，已移除）只覆盖 MuJoCo 中**从固定趴下姿态**翻身起立 → 自动切 himloco
  → 零到小前进指令；未复现任意倾倒/侧躺/楼梯/障碍，也未做真机验证。
- 自动交接没有底座高度/足端接触观测，使用 gravity + 默认姿态误差作为训练成功门的
  可观测子集；`down` 仍没有训练模型（旧 PD）。
- 录制环境：WSLg X11 抓屏会得到黑帧，因此视频由 Windows 侧按 MuJoCo WSLg 窗口
  （`msrdc`，标题 `MuJoCo : go2 scene (Ubuntu-22.04)`）区域抓帧后用 ffmpeg 编码。
  原始逐帧 / 日志未入库（`.log` 仍被 `.gitignore` 忽略）；视频也不留在工作树，需要时
  从 git 历史 `06b0906` 找回。
