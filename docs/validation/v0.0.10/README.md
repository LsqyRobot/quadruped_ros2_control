# v0.0.10 验证记录 — Webots R2025a + walk_natural v13 + PS5 控制演示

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

## 同步的结果

- **Webots `run_webots_smoke.sh`（v13，walk 窗口 8 s）：PASS**。StandUp `SUCCEEDED`；
  `vx=0.5` 8 s：`body_x=1.677 m`、`dist=1.677 m`（IMU yaw 投影 odometer），松杆零指令后仍
  `fsm_state=rl / rl_phase=locomotion`。起点 odometer `(-0.653, -0.411, 0.335)` → 终点
  `(-2.171, -1.123, 0.345)`。
- **MuJoCo** v13：StandUp 成功；`vx=0.5` 6 s：`body_x=2.018 m`（约 0.336 m/s）、
  `y +0.193 m`、`z 0.400→0.399 m`、无跌倒（`rt/sportmodestate` 只读探针）。
- **IsaacLab v13 评估**（IsaacLab 工程 `docs/WALK_NATURAL_V13.md`）：
  平地 384 env × 20 s 存活/跟踪 **100% / 100%**、实际速度 **0.511 m/s**；后大腿峰峰值
  **32.93° / 33.29°**（v11 为 57.57° / 58.52°，**−43%**）；髋内收 1.8°；摆足离地 5.53 cm；
  全地形（12 场景）平均存活 99.935%。
- **静态测试**：20 passed；Markdown 链接 0 missing。

## 限制 / 未验收

- v13 的低命令（vx=0.2–0.3）**尚未单独验收**；前代 v11 在一次连续测试中曾出现后退
  （v13 是否改善未测）。当前 smoke/演示使用 **vx=0.5**。
- Webots 的 `vy`/`rz`、fall recovery、随机摔倒、cancel、`mode:=fast`、长时稳定未测。
- Webots 实时倍率约 0.7–0.8×；MuJoCo 部署速度（0.336 m/s）低于 IsaacLab 评估（0.511 m/s），
  未做速度标定。
- 仿真、合成 UDP 输入，不是物理手柄/真机验收。
- 记录时段 WSL2 FastDDS 发现偶尔卡住（spawner 等 `/controller_manager` 超时，重试后成功；
  与模型无关），遇到时按 docs/troubleshooting 清理/重试。
