# SingleThreadedExecutor vs MultiThreadedExecutor — CPU 对比

- 日期：2026-12-26（Asia/Shanghai）
- 环境：WSL2 Ubuntu 22.04，i7-13700K（**24 逻辑 CPU**），ROS2 Humble，
  `controller_manager` 2.54.4，`unitree_mujoco` + MuJoCo 4.2.0，Conan 2.36.0
- 对比对象：**仓库自建的 `quadruped_control_node`**（`controller_manager` 2.54.4
  `ros2_control_node.cpp` 的副本，只增加 `--executor single|multi`）；两个 arm 使用
  **同一个二进制**，仅 executor 参数不同。
- 运行方式：`bash scripts/run_executor_cpu_benchmark.sh --runs 3`
  （注：该 CPU 基准在后续“关节顺序统一为 FL, FR, RL, RR”之前完成；executor 对比不依赖关节顺序，
  顺序变更后的功能由 29 项 pytest / 20 项 smoke 重新验证。）
  （8 s FIXEDSTAND + 8 s TROTTING 前进 `ly=0.25`；每 1 s 采样一行）
- 原始日志：[executor_cpu/](executor_cpu/)（`benchmark.log`、`single_run*.log`、
  `multi_run*.log`、`summary.md`、`summary.json`、每 trial 的完整 sim/control 日志）

## 结论（先说结果）

**实测没有观察到“大幅降低 CPU”**。在当前默认 Go2 栈里：

- `controller_manager` 进程 CPU：FIXEDSTAND 为 **35.38% vs 34.83%**（single vs multi，
  占单核），TROTTING 为 **39.76% vs 39.67%**；整栈（controller + sim + rsp）为
  **76.96% vs 75.43%**（stand）和 **80.68% vs 80.83%**（trot）。差异都在
  **±1–2 个百分点以内**（约 ±2%），落在本次运行的噪声范围内，single 在 stand 阶段
  甚至略高 2.0%。
- **明确的收益是线程数减半**：controller 进程线程数稳定从 **45 → 22**（少 23 个
  线程，等于本机硬件线程数 24 附近；`MultiThreadedExecutor` 会按硬件并发度起 worker）。
- 原因：`controller_manager` 2.54.4 的 **1000 Hz 实时更新循环是独立线程**，
  即 `read/update/write` 的 CPU 大头（约 35–40% 单核）不受 executor 选择影响；
  executor 只负责处理 ROS 回调/服务，默认负载很轻。`robot_state_publisher` 约
  **8% 单核**、`unitree_mujoco` 约 **32% 单核** 也都不受 executor 影响
  （且本次 `use_rviz:=false`，没有 RViz）。
- 因此：**SingleThreadedExecutor 作为默认值可以保留**（线程更少、CPU 无实质变差），
  但请把收益理解为“减少 23 个常驻线程/空闲 worker”，而不是大幅省 CPU。若要显著降低
  CPU，需要下一步评估 `controller_manager.update_rate`（当前 1000 Hz）、
  `robot_state_publisher` 发布频率、MuJoCo 渲染/窗口等；这些不在本次仅改 executor
  的对比范围内。

## 方法

| 项 | 设置 |
|---|---|
| 两臂 | `--executor single`（v0.0.2 新默认） vs `--executor multi`（与旧默认一致的 multi 行为） |
| 程序 | 同一 `quadruped_control_node` 二进制；源码基于 controller_manager 2.54.4 官方 `ros2_control_node.cpp`，只加 executor 选择 |
| 重复 | 每个 arm **3 trials**，按 single→multi / multi→single / single→multi 交替（trials 1–6） |
| 工作负载 | 每 trial 先 `ensure_fixed_stand`，然后 8 s FIXEDSTAND（零输入），再 8 s TROTTING（`ly=0.25` 前进）；每 1 s 采样 |
| 采样 | 直接读 `/proc/<pid>/stat` 的 utime+stime 增量；1 s 窗口；24 逻辑核 |
| 单位 | `controller` / `sim` / `rsp` / `control` / `stack` 为**占一个逻辑核的百分比**（`top` 风格，100% = 满一个核）；`host` 为全部 24 核的 busy% |
| 统计 | n=24 个 1 s 样本/arm/phase（3 trials × 8 s）；mean ± sample std |
| 有效性 | 所有 6 trials 的 stand/trot 状态、roll/pitch、FSM 均有效（见 summary.json） |

边界定义：`controller` = `quadruped_control_node` 进程（controller_manager）；
`sim` = `unitree_mujoco` 进程组；`rsp` = `robot_state_publisher`；`control` =
controller + rsp + `ros2 launch` 等控制进程组；`stack` = control + sim；`host`
= 全机（受 Windows/WSL 其他负载影响，噪声明显，不作为 A/B 判据）。

## 结果

### 1. 进程 CPU（mean ± sample std，% of one logical core；n=24）

| phase | metric | single | multi | single − multi | 相对 multi |
|---|---|---:|---:|---:|---:|
| FIXEDSTAND | controller | 35.38 ± 1.84 | 34.83 ± 2.14 | +0.54 pp | +1.6% |
| FIXEDSTAND | control 全部 | 44.02 ± 2.72 | 43.08 ± 2.62 | +0.95 pp | +2.2% |
| FIXEDSTAND | sim | 32.94 ± 1.70 | 32.35 ± 1.60 | +0.59 pp | +1.8% |
| FIXEDSTAND | stack | 76.96 ± 4.27 | 75.43 ± 3.94 | +1.53 pp | +2.0% |
| TROTTING | controller | 39.76 ± 1.99 | 39.67 ± 1.95 | +0.09 pp | +0.2% |
| TROTTING | control 全部 | 48.12 ± 2.74 | 47.90 ± 2.49 | +0.21 pp | +0.4% |
| TROTTING | sim | 32.56 ± 1.44 | 32.93 ± 1.67 | −0.37 pp | −1.1% |
| TROTTING | stack | 80.68 ± 4.07 | 80.83 ± 3.97 | −0.15 pp | −0.2% |

逐 trial 的 stack 均值也一致：stand 的 single 为 77.46 / 75.19 / 78.22%，multi 为
75.54 / 74.89 / 75.85%；trot 的 single 为 81.25 / 80.63 / 80.15%，multi 为
81.10 / 80.62 / 80.76%。没有 single 稳定更省 CPU 的趋势。

`host` 全机 busy 在本次运行里两边均值相同（stand 5.36% vs 5.36%，trot 5.38% vs
5.38%），但单秒值明显受宿主其它负载影响（2–12% 波动），只能当背景信息，不能据此
判断 executor 优劣。

### 2. 线程数（明确收益）

| executor | controller 进程线程数（median / min / max） |
|---|---:|
| single | **22 / 22 / 22** |
| multi | **45 / 45 / 45** |

`MultiThreadedExecutor` 按 24 逻辑核创建了额外的 callback worker；single 保留
DDS、rclcpp、controller_manager 更新线程等基础线程。线程数下降 51%，但常驻 idle
worker 不消耗多少 CPU。

### 3. 功能与稳定性

6 个 benchmark trial 全部在 8 s FIXEDSTAND → 8 s TROTTING → 回 FIXEDSTAND 过程中
保持 `roll/pitch < 0.35 rad`、FSM 状态正确、无 trial error；说明两条 executor 路径
在本次负载下都能正常工作。full pytest 29 项也在 single 默认下通过
（见 [pytest.log](pytest.log)）。

## 使用 / 复现

```bash
# 默认 single：
bash scripts/run_control.sh
# 需要旧的 multi 行为时：
bash scripts/run_control.sh control_executor:=multi
# 或 CONTROL_EXECUTOR=multi bash scripts/run_control.sh

# 运行 A/B 对比（只在 WSLg 可用且没有其它 unitree_mujoco 时）：
bash scripts/run_executor_cpu_benchmark.sh --runs 3
# 可选：缩短/加长；--executors single,multi；--stand-seconds 8 --trot-seconds 8

# 对正在运行的栈做 1 行/秒 CPU 监控（自动发现进程组）：
python3 scripts/cpu_monitor.py --duration 30
```

日志位置：benchmark 在 `build/executor_cpu/`（本次归档到
`docs/validation/v0.0.2/executor_cpu/`）。`scripts/cpu_monitor.py` 也可单独用：
`--control-pgid`/`--sim-pgid` 可显式指定，默认自动发现。

## 解释与后续

- 当前 `ros2_control_node`（controller_manager 2.54.4）默认确实是
  `MultiThreadedExecutor`；我们在仓库内提供可切换副本，让默认迁移到 single 成为
  可验证、可回退的选择。
- 只改 executor 不能减少 1000 Hz 更新循环的 CPU；`controller` 进程约 35–40% 单核
  主要来自它。若 CPU 降低是更强目标，可后续做：
  1. 评估把 `controller_manager.update_rate` 从 1000 Hz 降到 500/200 Hz 对控制
     稳定性和 FSM 过渡的影响（需要重新跑完整测试，可能改变行为，未在本次改动）；
  2. `robot_state_publisher`（约 8% 单核）的发布频率/`ignore_timestamp` 等；
  3. 仿真端 `unitree_mujoco`（约 32% 单核）的渲染/物理步长设置。
- 以上 CPU 数字是这台 24 逻辑核 WSL2 机器的单次快照；换机器、换后台负载会变化。
  更可靠的做法是复跑 `run_executor_cpu_benchmark.sh` 并用相同日志字段比较。
