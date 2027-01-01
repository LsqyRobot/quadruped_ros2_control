# 验证记录

本分支的独立实验见 [AS2-W 轮臂开门](../rsi/wheel_arm.md)，包含 MuJoCo、Webots 和 ROS 2 的验证。

已发布基线见 [v0.0.10/README.md](v0.0.10/README.md)。

- Webots R2025a + `walk_natural` v13 + PS5 控制演示 + 时间源选择：MP4 / GIF / contact sheet；
  Webots 8 s smoke PASS（默认 sim time，body_x 1.523 m；wall 回退 1.598 m；stats 500/50/50 Hz sim）；
  MuJoCo 6 s 2.018 m（v0.0.10 wall 回归 1.999 m）；低命令等限制见记录。

历史记录：

- [v0.0.9/README.md](v0.0.9/README.md) — Webots + PS5 控制视频（v11 权重，已被 v13 替换）。
- [v0.0.6/README.md](v0.0.6/README.md) — 3 状态 FSM + StandUp Action / 随机摔倒演示基线。
