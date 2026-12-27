# 验证记录索引

当前版本只保留 **v0.0.6** 的验证资料：

- [v0.0.6/README.md](v0.0.6/README.md) — 3 状态 FSM + StandUp Action（无 FIXEDSTAND）、rqt、
  随机摔倒演示（含当前视频/GIF/contact sheet/指标 JSON）。

## 历史版本（已移至 git 历史）

按用户要求（2026-12-27），**v0.0.1 / v0.0.2 / v0.0.3 / v0.0.5 的整个验证目录**
（README、日志、JSON、当时的截图、录屏）以及 `docs/images/` 下的 v0.0.1 截图都已从当前
工作树移除；只保留在 git 历史中。清理前最后包含完整历史验证内容的提交是 **`06b0906`**
（`Add random fallen-pose StandUp demo with video and reproducible scripts`）。

找回方式（不改动当前工作树）：

```bash
# 看某个历史文档
git show 06b0906:docs/validation/v0.0.5/README.md | less

# 把某段历史目录导出到 /tmp 查看
mkdir -p /tmp/history-validation
git archive 06b0906 docs/validation/v0.0.5 | tar -x -C /tmp/history-validation

# v0.0.1 的历史截图
git archive 06b0906 docs/images | tar -x -C /tmp/history-validation
```

历史内容速查（均在 `06b0906`）：

- v0.0.1：`docs/validation/v0.0.1/`、`docs/images/v0.0.1-*.webp|png`
- v0.0.2：`docs/validation/v0.0.2/`（executor CPU 基准、Conan 证据等）
- v0.0.3：`docs/validation/v0.0.3/`（单命令 launch、RL pipeline、后端对比）
- v0.0.5：`docs/validation/v0.0.5/`（旧 4 状态/旧 rqt 宏；旧录屏 / contact sheet / rqt 截图）

当前行为请以代码、[docs/state_machine/README.md](../state_machine/README.md) 与
[docs/validation/v0.0.6/README.md](v0.0.6/README.md) 为准；旧验证记录只作历史参考，
不要按其中已删除的 FIXEDSTAND / 旧 rqt 宏 / 旧 `2→2→3` 流程理解当前设计。
