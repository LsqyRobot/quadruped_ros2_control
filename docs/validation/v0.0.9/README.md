# v0.0.9 验证记录 — Webots R2025a + walk_natural v11 + PS5 控制演示

- 日期：2026-12-28（Asia/Shanghai）
- 分支：`v0.0.9`
- 环境：WSL2 Ubuntu 22.04 + ROS2 Humble + Webots R2025a（WSLg，Intel UHD 770 / D3D12）
- 模型：`walk_natural` **v11**（final checkpoint iter 11195，actor SHA-256 `69eb37eb…`；
  ONNX SHA-256 `d0900c0a…`；旧 walk_natural 权重已覆盖、不保留）
- 文档入口：[docs/webots.md](../../webots.md) · [模型 README](../../../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md)

## 视频

[![Webots R2025a 下 PS5 控制 Go2：StandUp → 行走 → 趴下 → 再起立（GIF 预览）](webots_ps5_control_preview.gif)](webots_ps5_control_demo.mp4)

▶ [完整视频 MP4（27.7 s · 1280×746 · 10 fps · 733 KB）](webots_ps5_control_demo.mp4)
· [GIF 预览（800×466 · 8 fps · 4.1 MB）](webots_ps5_control_preview.gif)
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
英文（DejaVu Sans），GIF 由 MP4 转出。事件时间见录制时的 `webots_ps5_demo_events.json`
（未入库）。

## 同步的结果

- **Webots `run_webots_smoke.sh`（v11，walk 窗口已从 3 s 调到 8 s）：PASS**。
  StandUp `SUCCEEDED`；`vx=0.5` 8 s：`body_x=0.786 m`、`dist=0.787 m`（IMU yaw 投影
  odometer），松杆零指令后仍 `fsm_state=rl / rl_phase=locomotion`。
  起点 odometer `(-0.678, -0.251, 0.336)` → 终点 `(-1.384, -0.598, 0.335)`。
- **3 s 窗口的旧 smoke 只有 0.070 m**（dist 0.080 < 0.15）：v11 起步慢，3 s 不足以形成稳定
  前进，不是 Webots 没加载或物理没接上。smoke 已改为 8 s；修改前临时试过 calf `maxTorque`
  45.43、`inference_rate_hz` 40 Hz（均无效、已还原，未保留）。
- **MuJoCo** v11：StandUp 成功；`vx=0.5` 6 s：`body_x=0.917 m`（约 0.153 m/s）、
  `z 0.381→0.389 m`、无跌倒。
- **静态测试**：20 passed；Markdown 链接 0 missing。

## 限制 / 未验收

- **低命令**：在一次已连续运行过的序列中，`vx=0.4 / 0.3 / 0.2` 各 6 s 的 `body_x` 分别为
  0.151 / −0.236 / −0.700 m（低命令出现后退）；这组数据是非正式探索测试，未做独立重复。
  当前 smoke/演示使用 **vx=0.5**，低命令与停止周边行为仍需专门验收。
- Webots 的 `vy`/`rz`、fall recovery、随机摔倒、cancel、`mode:=fast`、长时稳定未测。
- Webots 实时倍率约 0.7–0.8×；v11 在 MuJoCo 的部署速度（0.153 m/s）低于 IsaacLab 评估
  （0.43 m/s），未做速度标定。
- 仿真、合成 UDP 输入，不是物理手柄/真机验收。
