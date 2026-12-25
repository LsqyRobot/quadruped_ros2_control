# v0.0.2 实测记录 — MuJoCo 4.2.0 + Conan 2 + 完整 pytest

- 日期：2026-12-26（Asia/Shanghai）
- 分支：`v0.0.2`，基线 `main@36adc25`（`v0.0.1` 合并后）；上游基线 `main@5434c58`
- 环境：WSL2 Ubuntu 22.04.5 LTS（内核 `6.6.87.2-microsoft-standard-WSL2`）、ROS2 Humble、
  GCC 11.4、CMake 3.22.1、Python 3.10.12、pytest 6.2.5、Conan 2.36.0
- 本版本目标：MuJoCo **4.2.0** 升级、Conan 2 外部 native 依赖、完整自动测试套件

## 结果摘要

| 验收项 | 结果 | 证据 |
|---|---|---|
| 完整 pytest 套件 `bash scripts/run_tests.sh` | **29 passed, 0 failed** — 17 静态/契约 + 12 MuJoCo 4.2.0 集成 | [pytest.log](pytest.log)、[measurements.jsonl](measurements.jsonl)、[session_logs/](session_logs/) |
| Executor CPU A/B（追加） | single 线程 45→22，CPU 基本持平（stand stack 76.96% vs 75.43%；trot 80.68% vs 80.83% 单核） | [executor_cpu_comparison.md](executor_cpu_comparison.md)、[executor_cpu/](executor_cpu/) |
| 保留的 smoke 验收 `bash scripts/verify_mujoco_sim.sh` | **20 / 20 PASS**，34.5 s | [verify_mujoco_sim.log](verify_mujoco_sim.log)、[verify_summary.json](verify_summary.json) |
| Conan 最小消费者 `bash scripts/conan_verify.sh` | **PASS** | [conan_verify.log](conan_verify.log) |
| 运行时链接 / CMake cache | `libmujoco.so.4.2.0`、`libddsc*` 全部来自 `~/.conan2/p/b/...`；`*_DIR=build/conan` | [runtime_linkage.txt](runtime_linkage.txt) |
| MuJoCo 4.2.0 构建 / 模型 / GUI / E2E | 适配补丁构建成功；模型统计一致；窗口可见；E2E 通过 | [mujoco_4_2_0_upgrade.md](mujoco_4_2_0_upgrade.md) 及原始日志 |
| `source scripts/env.sh`（bash 与 zsh） | `mj_versionString=4.2.0`，`/opt` 旧路径已从 `LD_LIBRARY_PATH` 移除 | [runtime_linkage.txt](runtime_linkage.txt)（bash）；zsh 见下文 |

最终 pytest 汇总：`29 passed, 1 warning`（241.22 s，约 4 分 01 秒；唯一 warning 是 ROS2 xacro
在 Python 3.11 上的私有变量提示，非测试失败）。完整 29 行 PASS 列表见
[pytest.log](pytest.log)。日志中 `PYTEST_RC=0`。

## 1. 复现命令

```bash
cd ~/quadruped_ros2_control
git checkout v0.0.2

# 从 v0.0.1 升级 / 全新安装：清掉旧 build cache，由 setup_env 生成 Conan 环境
rm -rf build install log
bash scripts/setup_env.sh       # apt + pinned sources + 4.2.0 patch + Conan + unitree_mujoco
bash scripts/build.sh          # colcon + Conan toolchain，6 个包

# 验收（互斥：Unitree DDS domain 1 同时只能一个仿真器）
bash scripts/run_tests.sh       # pytest：ROS domain 43，约 4–5 分钟
bash scripts/verify_mujoco_sim.sh   # 20 项 smoke：ROS domain 42
bash scripts/conan_verify.sh    # Conan 最小消费者验证
bash scripts/run_executor_cpu_benchmark.sh --runs 3  # executor A/B；ROS domain 44
```

`run_tests.sh` / `verify_mujoco_sim.sh` 都会自行启停 MuJoCo + 控制栈；前提是
`DISPLAY` 可用且没有其它 `unitree_mujoco` 在运行。日志/测量写入
`build/test_v002/` 与 `build/verify_v002/`，其中本次关键文件已复制到本目录。

## 2. pytest 套件（29 项）

测试设计/覆盖见 [`tests/README.md`](../../../tests/README.md)。简单说：

- **17 项静态/契约**（`tests/test_static_config.py`）：xacro 展开的 Go2 运动链、
  `<ros2_control>` 的 12 关节 5 命令/3 状态接口 + IMU/足力/里程计传感器接口、
  controller_manager/FSM 控制器配置契约、IMU broadcaster、两个 plugin XML、
  `mujoco.launch.py` 参数与 `USE_RVIZ=false` 系列、`control_executor` 默认
  single 与 `CONTROL_EXECUTOR=multi` 覆盖、已加载 MuJoCo 4.2.0、外部 Go2 配置、
  4.2.0 patch 反向应用检查。
- **12 项 MuJoCo 4.2.0 集成**：启动/版本/链接/话题频率（含默认 SingleThreadedExecutor
  日志）；PASSIVE → FIXEDDOWN →
  FIXEDSTAND；FREE STAND（高度/俯仰/横滚/ yaw 输入）；SWING TEST 右前腿；
  BALANCE TEST 身体控制；TROTTING 前进/后退/左右侧移/左右转向；真实
  `keyboard_input` 节点经 `script(1)` PTY 遥控。
- 集成测试通过 `scripts/run_mujoco.sh` / `run_control.sh` 启动用户实际使用的
  Conan + 4.2.0 二进制（`use_rviz:=false`），检查 `ldd` 的 MuJoCo 4.2.0 与
  `/usr/local` 旧库排除。
- 为避开 v0.0.1 步态对前置物理状态的敏感性，**每个 trot 方向测试各自重启**
  仿真/控制器；日志按会话保存为 `session_logs/control_runN.log`、
  `mujoco_runN.log`（`N=2..7`；初始会话为 `control.log`）。`measurements.jsonl` 保存每次方向的测量。

### 2.1 本次 trot 方向测量

| 方向 / 输入 | dx_body (m) | dy_body (m) | yaw start → end (rad) | roll / pitch (rad) | z (m) | avg_abs_qdot (rad/s) | avg gyro z (rad/s) |
|---|---:|---:|---|---|---:|---:|---:|
| 前进 ly=+0.25 × 3.0 s | +0.381 | +0.006 | -0.000 → +0.004 | -0.016 / -0.002 | 0.400 | 1.20 | -0.001 |
| 后退 ly=−0.25 × 3.0 s | -0.373 | +0.020 | -0.000 → +0.001 | -0.009 / +0.012 | 0.399 | 1.17 | -0.002 |
| 侧移右 lx=+0.35 × 1.8 s | -0.008 | -0.278 | -0.000 → +0.002 | -0.006 / +0.011 | 0.400 | 1.17 | +0.001 |
| 侧移左 lx=−0.35 × 1.8 s | +0.039 | +0.264 | -0.000 → -0.005 | +0.026 / -0.005 | 0.400 | 1.15 | +0.003 |
| 转向左 rx=+0.45 × 1.2 s | +0.012 | -0.011 | -0.000 → -0.089 | +0.002 / +0.010 | 0.398 | 0.81 | -0.057 |
| 转向右 rx=−0.45 × 1.2 s | +0.018 | -0.004 | -0.000 → +0.096 | +0.002 / +0.009 | 0.397 | 0.83 | +0.074 |

说明：`dx_body`/`dy_body` 是从基座 odom 世界位移旋转到起始 yaw 的 body frame；
`yaw_start→yaw_end` 是 IMU 的 `atan2` yaw（运动停止时刻）；`avg_qdot` 是 `/joint_states`
平均绝对关节速度（TROTTING 运动段）；`avg_gyro_z` 是运动段 IMU z 陀螺均值。
各方向的安全输入包络（`ly=±0.25×3.0 s`、`lx=±0.35×1.8 s`、`rx=±0.45×1.2 s`）
是在多次试跑后确定的；**更大/更长的侧移与转向曾偶发倒地**，不作为已验收能力，
见第 5 节与 `todo.md`。

### 2.2 测试暴露并修复的控制器问题

在把测试铺开到所有 FSM 模式/方向的过程中，发现并修复（本次 `v0.0.2`）：

1. `StateTrotting::enter()` 未清除 `d_yaw_cmd_past_`：上一轮 TROTTING 的 yaw
   滤波值会残留到下一次进入。
2. TROTTING 步态相位来自 `WaveGenerator::start_t_`（构造后相对系统时间恒定），
   进入/重新起步时步态相位是任意的；改为每次开始步进时 `resetPhase()` 从 phase 0
   开始，与直观的“重新起步”语义一致，也消除了部分偶发起始抖振。
3. `WaveGenerator::switch_status_` 构造时未初始化（Eigen 定长矩阵），可能带入
   随机状态；已 `setZero()`。
4. `sportmode_probe` 在快速重复调用后偶发 CycloneDDS 析构断言；只读探针打印后
   直接 `_Exit()`，不再跑静态析构。
5. 步态稳定性不足并未完全解决：长时/大输入仍可能失稳，测试用安全包络 + 每个
   方向重启隔离；这是已知遗留（`todo.md` §1），不是“已稳定”。

### 2.3 仅静态子集

```bash
bash scripts/run_tests.sh -m "not integration"
```

本次 `17 passed, 12 deselected`（约 1 秒，xacro 同一 warning）。可用于改 xacro /
配置后快速契约检查；无需启动仿真（但仍需已 build 的 ROS 环境）。

### 2.4 SingleThreadedExecutor 与 CPU 对比（追加）

- v0.0.2 默认 executor 改为仓库自建 `quadruped_control_node` 的
  **SingleThreadedExecutor**（`controller_manager` 2.54.4 官方 `ros2_control_node`
  的副本，加 `--executor single|multi`；1000 Hz 更新线程逻辑不变）。`test_01`
  断言日志含 `Controller manager executor: single (SingleThreadedExecutor)`；
  `control_executor:=multi` / `CONTROL_EXECUTOR=multi` 可回退。
- A/B 基准：同一二进制、3 trials/arm、每 trial 8 s FIXEDSTAND + 8 s TROTTING 前进，
  1 s 采样；原始日志 [executor_cpu/](executor_cpu/)，方法/完整表格见
  [executor_cpu_comparison.md](executor_cpu_comparison.md)。
- 结果：single 的明确收益是 controller 线程数 **45→22**；**CPU 基本持平**
  （FIXEDSTAND 整栈 76.96% vs 75.43%；TROTTING 80.68% vs 80.83%，占单核，n=24，
  差异在 ±1–2 pp 噪声内；controller 35.38/39.76 vs 34.83/39.67）。1000 Hz 更新线程、
  `unitree_mujoco`（~32% 单核）与 `robot_state_publisher`（~8% 单核）是大头，
  executor 只处理轻量回调。不要把它宣传为“大幅降低 CPU”。
- 追加后全量 pytest **29 passed**（17 静态 + 12 集成，single 默认），20 项 smoke
  仍 20/20 PASS（single 默认）。

## 3. 20 项 smoke 验收

`bash scripts/verify_mujoco_sim.sh` — **20 / 20 PASS**，2026-12-25T23:34:24Z 至
23:34:59Z（34.5 s；本地时间 2026-12-26 07:34 CST），ROS domain 42。日志：
[verify_mujoco_sim.log](verify_mujoco_sim.log)；机器可读结果：
[verify_summary.json](verify_summary.json)。关键指标：

| 指标 | 实测 |
|---|---|
| `/joint_states` → 24.8 Hz，IMU → 23.8 Hz（阈值 >20 Hz） | 通过 |
| 初始俯卧 → FIXEDSTAND | `z 0.117 → 0.386 m`；`pitch −0.030 rad` |
| FIXEDSTAND 12 关节姿态 | 全部在 `stand_pos` 容差内；平均 \|q̇\| = 0.086 rad/s |
| TROTTING 平均 \|q̇\| | 1.189 rad/s（阈值 >0.5） |
| 前进位移（3 s, ly=0.25） | **+0.371 m**（dx +0.370, dy +0.020）；trot 后 `z=0.401 m` |
| 回 FIXEDSTAND | 12 关节再次满足站立姿态；`z=0.390 m` |
| FSM 顺序 | passive → fixed down → fixed stand → trotting → fixed stand；无 FATAL；进程存活 |

参数/阈值与 v0.0.1 的 20 项一致，仅升级到 MuJoCo 4.2.0 + Conan 环境。

## 4. Conan 2 验证

- 版本：Conan **2.36.0**，用户 venv `~/.local/venvs/conan`，cache `~/.conan2`。
- 包：`mujoco/4.2.0#5e62413f…`（pkg id `63fead08…`，官方 4.2.0 tar sha256
  `dcee29be…`）；`unitree_sdk2/2.0.0+be1afa8#61277281…`（pkg id `63fead08…`，
  含 bundled CycloneDDS 0.10.2）。
- 本次实际执行的命令（已验证）：`bash scripts/setup_env.sh`（内部调用
  `conan_install.sh`）；`bash scripts/build.sh`；`bash scripts/conan_verify.sh`。
- `conan_verify.sh` **PASS**：CMakeCache 的 `mujoco_DIR` / `unitree_sdk2_DIR` 均为
  `build/conan`；`ldd`/`dladdr` 指向 `~/.conan2`，无 `/opt` 或 `/usr/local`；
  运行 `mj_versionString()=4.2.0`、`mj_loadXML/mj_step` 与
  `ChannelFactory::Init/Release("lo")` 成功。见 [conan_verify.log](conan_verify.log)。
- 集成后运行时链接：`libhardware_unitree_sdk2.so` 与 `unitree_mujoco` 的
  `ldd` 中 `libmujoco.so.4.2.0`、`libddscxx.so.0`、`libddsc.so.0` 全部指向
  `~/.conan2/p/b/...`；`build/hardware_unitree_sdk2/CMakeCache.txt` 的
  `CMAKE_TOOLCHAIN_FILE` 指向 `build/conan/conan_toolchain.cmake`，
  `unitree_sdk2_DIR=build/conan`；unitree_mujoco 的 `mujoco_DIR` /
  `unitree_sdk2_DIR` 同样是 `build/conan`。见 [runtime_linkage.txt](runtime_linkage.txt)。
- bash 与 zsh 的 `source scripts/env.sh` 都验证过：`ROS_DISTRO=humble`、
  `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`、`ctypes` 加载 4.2.0，`LD_LIBRARY_PATH`
  以 Conan 两个 lib 目录开头，且不含 `/opt/unitree_robotics/lib`、`/opt/mujoco/lib`。
- 本次没有写 `/opt`、没有运行 `ldconfig`；旧 `/opt`、`/usr/local` 旧文件仍在本机
  但被 `env.sh` 的 `LD_LIBRARY_PATH` 规则排在高优先级之外。
- Conan 专项（recipes、boundary、runtime precedence、lock、clean CONAN_HOME 等）：
  [`conan/README.md`](../../../conan/README.md)、`conan/evidence/`；环境快照见
  [conan_environment.txt](conan_environment.txt)。

## 5. MuJoCo 4.2.0 升级验证

- 官方 `mujoco-4.2.0-linux-x86_64.tar.gz`，sha256
  `dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152`；4.2.0 自带
  `lib/cmake/mujoco` 与 `libmujoco.so.4.2.0`，不再需要 3.3.3 的手写 CMake shim。
- 兼容补丁（2 文件，+19/−18）：
  [`scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`](../../../scripts/patches/unitree_mujoco_mujoco_4.2.0.patch)，
  sha256 `5e74025bbc207d913529fe7b39f853421c4e4083a7c1dde608949d8616fcb5a7`；
  干净 `ace9423` 上 `git apply --check` 通过并从零编译成功。详细错误/修法见
  [mujoco_4_2_0_upgrade.md](mujoco_4_2_0_upgrade.md)。
- 模型：`loadXML` 无警告，Go2 模型统计量（nq=19、nv=18、nu=12、nbody=18、ngeom=57、
  njnt=13、nsensor=45、nsensordata=56、nkey=1）与 3.3.3 一致；零控制 6 s 被动跌落
  轨迹一致到 `1e-6`、base z 0.077110、足端接触力差 ≤0.003 N（原始对比：
  [mujoco_3_3_3_probe.log](mujoco_3_3_3_probe.log)、[mujoco_4_2_0_probe.log](mujoco_4_2_0_probe.log)）。
  唯一默认差异 `ccd_iterations` 50 → 35；未观察到 Go2 影响，未改回。
- GUI：WSLg 窗口 `MuJoCo` 1706×960 可见（`xwininfo`：Map State IsViewable，
  [mujoco_4_2_0_window_xwininfo.txt](mujoco_4_2_0_window_xwininfo.txt)）；
  lowstate 探针 12 s 收 10664 条（~889 Hz），foot_force 稳定
  （[mujoco_4_2_0_window_lowstate.log](mujoco_4_2_0_window_lowstate.log)）。
- 4.2.0 仿真器 + 已有控制栈 E2E：PASSIVE→FIXEDDOWN→FIXEDSTAND→TROTTING→FIXEDSTAND
  成功；FIXEDSTAND z=0.386 m，2.5 s `ly=0.20` 前进 +0.284 m，全程 sim 无
  warning/error（[mujoco_4_2_0_fsm_test.log](mujoco_4_2_0_fsm_test.log)、
  [mujoco_4_2_0_e2e_timeline.txt](mujoco_4_2_0_e2e_timeline.txt)、
  [mujoco_4_2_0_transitions.log](mujoco_4_2_0_transitions.log)）。
- 集成后（Conan + 4.2.0 + 本仓库 6 包）完整 pytest/verify 即本轮主结果（第 1–3 节）。

## 6. 已知限制与说明

- **TROTTING 稳定边界**：完整的 29 项在最终隔离方案下通过；但在调试期间，较大
  输入（尤其 `lx=±0.45 × 2.0 s` / `rx=±0.45 × 2.0 s`）在完整套件偶发倒地，
  同一输入不同运行不一致。最终测试改为安全包络（§2.1），每个方向重启仿真/控制器，
  并记录原始测量；这不是对任意输入/连续运动稳定性的证明。根因分析和调参项在
  [`todo.md`](../../../todo.md) §1。此前 28 项版本在隔离方案下连续两次全量通过；
  追加 single-executor 改动与 executor 测试后，本轮 29 项在 single 默认下全量通过。
- **Executor / CPU**：single 默认只减少线程数（45→22），没有大幅降低 CPU；见 §2.4 与
  [executor_cpu_comparison.md](executor_cpu_comparison.md)。要显著降低 CPU，需评估
  `controller_manager.update_rate`（1000 Hz）、`robot_state_publisher` 频率与渲染设置
  （未在本次改动，已列入 `todo.md` §2）。
- **启动瞬态**：控制栈在 FIXEDSTAND 时热重启仿真器曾导致一次基座倒地（rpy≈π）；
  之后复测两次正常。流程建议先启动仿真器（初始 PASSIVE）再启动控制栈，或重启后
  先发 command=1 回 PASSIVE；详见 todo.md。
- **仅 Go2 + 默认 scene.xml**；未测其他机型/地形/传感器融合/OCS2/RL/Gazebo/真实机器人。
- **Conan 边界**：仅 Linux x86_64 的 `mujoco/4.2.0` 与 `unitree_sdk2`；ROS/apt/
  colcon 不变；`unitree_mujoco` 仍是外部源码；无 CI/干净 Ubuntu 镜像验收；
  apt 未锁版本；旧 `/opt` 与 `/usr/local` 文件仍在测试机。见 `conan/README.md`
  与 `todo.md` §4。
- **测试环境**：WSLg 需要 `DISPLAY`；pytest 集成约 4–5 分钟；每次 trot 方向重启约
  8–10 s；Unitree DDS domain 1 单实例；`tests/README.md` 有说明。
- 4.2.0 的 unitree_mujoco UI 仍是 3.3 时代（无新 Sleep Tol/FricMix/SolMix 控件，
  仍有废弃 SDF Init 项）；仅外观，未扩补丁。
- **收尾阶段的 CycloneDDS 断言（1/7 会话）**：`session_logs/control_run2.log` 中，
  `quadruped_control_node` 在测试全部 PASS 后、SIGINT 停栈阶段触发 CycloneDDS-C++
  `EntityDelegate::prevent_callbacks(): Assertion 'false' failed` 并打印 backtrace。
  它发生在 teardown、不影响 pytest 断言；与 v0.0.1 遗留的 DDS 回调/析构线程安全
  问题相关（`todo.md` §2），本次未修复。其余 6 个会话没有该 backtrace。

## 7. 证据索引

| 文件 | 内容 |
|---|---|
| [setup_env.log](setup_env.log) | 清空 build/install/log 后 `setup_env.sh` 的输出（Conan 安装、unitree_mujoco 4.2.0 构建、环境完成） |
| [pytest.log](pytest.log) | 最终全量 `scripts/run_tests.sh` 原始输出（29 passed） |
| [session_logs/](session_logs/) | 最终 pytest 的 7 组仿真/控制会话日志（初始 + 6 次重启：`mujoco*.log`、`control*.log`）、`keyboard.typescript` |
| [measurements.jsonl](measurements.jsonl) | 6 个 trot 方向的原始测量；§2.1 表的数据源 |
| [executor_cpu_comparison.md](executor_cpu_comparison.md) | SingleThreadedExecutor vs MultiThreadedExecutor CPU 对比方法与解释 |
| [executor_cpu/](executor_cpu/) | A/B 基准的 `benchmark.log`、逐秒/逐 trial 日志、`summary.md`、`summary.json` |
| [verify_mujoco_sim.log](verify_mujoco_sim.log) / [verify_summary.json](verify_summary.json) | 20 项 smoke 日志 / 机器可读结果与详细指标 |
| [conan_verify.log](conan_verify.log) | Conan 最小消费者检查日志（PASS） |
| [runtime_linkage.txt](runtime_linkage.txt) | `env.sh` 后 `LD_LIBRARY_PATH`、`ctypes` 4.2.0、`ldd`、RUNPATH、CMakeCache、Conan 包列表 |
| [conan_environment.txt](conan_environment.txt) | Conan/系统/固定版本环境快照 |
| [mujoco_4_2_0_upgrade.md](mujoco_4_2_0_upgrade.md) | MuJoCo 4.2.0 升级报告（兼容补丁、模型对比、GUI/E2E、风险） |
| [mujoco_4_2_0_fsm_test.log](mujoco_4_2_0_fsm_test.log)、[mujoco_4_2_0_e2e_timeline.txt](mujoco_4_2_0_e2e_timeline.txt)、[mujoco_4_2_0_e2e_sim.log](mujoco_4_2_0_e2e_sim.log) | 4.2.0 仿真器 + 控制栈 E2E 原始日志 |
| [mujoco_4_2_0_transitions.log](mujoco_4_2_0_transitions.log) | 4.2.0 E2E FSM 日志 |
| [mujoco_4_2_0_window_xwininfo.txt](mujoco_4_2_0_window_xwininfo.txt)、[mujoco_4_2_0_window_lowstate.log](mujoco_4_2_0_window_lowstate.log)、[mujoco_4_2_0_window_sim.log](mujoco_4_2_0_window_sim.log) | WSLg GUI、低状态探针与 sim 日志 |
| [mujoco_3_3_3_probe.log](mujoco_3_3_3_probe.log)、[mujoco_4_2_0_probe.log](mujoco_4_2_0_probe.log) | 3.3.3 vs 4.2.0 模型/被动跌落对比原始探针输出 |
| `conan/evidence/`（仓库） | 37 个 Conan 原始证据（clean CONAN_HOME、lock、colcon、RPATH、recipes 等） |
| `docs/validation/v0.0.1/` | v0.0.1（MuJoCo 3.3.3）历史验收，保留不改 |

> 说明：原始日志中的 PID、Conan cache 路径（`~/.conan2/p/b/...`）、时间戳是
> 2026-12-26 本次运行的快照；重新生成环境后这些绝对路径可能变化。
> [mujoco_4_2_0_upgrade.md](mujoco_4_2_0_upgrade.md) 是升级阶段（Conan 集成前）
> 的原始工作记录，其中 `/tmp/mj420` 路径是临时目录；最终集成验收以本目录其它
> 文件为准。
