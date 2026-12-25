# MuJoCo 4.2.0 升级适配报告 (task-3)

- 日期: 2026-12-26 (Asia/Shanghai)
- 仓库: `/home/lsqy_robot/quadruped_ros2_control`, 分支 `v0.0.2` @ `36adc25`
- 范围: 仅新增 `scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`；实验/构建/日志在 `/tmp/mj420`，SDK 安装到 `/opt/mujoco-4.2.0`。未改 `/opt/mujoco`、`~/quadruped_deps` 主目录、仓库其它文件；未 commit/push。

## 1. 交付物

### 补丁

- 路径: `/home/lsqy_robot/quadruped_ros2_control/scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`
- sha256: `5e74025bbc207d913529fe7b39f853421c4e4083a7c1dde608949d8616fcb5a7`
- 基线: `/tmp/unitree_mujoco_ref` @ `ace942311ffef188d6ce15fc6728a1aafceeba63` (clean，无 3.3.3 补丁)
- diffstat: `2 files changed, 19 insertions(+), 18 deletions(-)`
  - `simulate/src/mujoco/simulate.cc`
  - `simulate/src/mujoco/simulate.h`
- 不含 `config.yaml` 改动。已用干净的 `git clone` @ ace9423 验证 `git apply --check` 通过、`git apply` 后重新 cmake configure/build 成功（`/tmp/mj420/verify_apply`）。

### MuJoCo 4.2.0 安装

- 前缀: `/opt/mujoco-4.2.0` (root:root, 只读使用；由官方 tar `--strip-components=1` 解压，sha256 已核对为 `dcee29be...03df3152`)
- 关键文件: `/opt/mujoco-4.2.0/lib/libmujoco.so.4.2.0` (SONAME `libmujoco.so.4.2.0`), `/opt/mujoco-4.2.0/lib/cmake/mujoco/{mujocoConfig,mujocoConfigVersion,mujocoTargets,mujocoTargets-release}.cmake`, `include/mujoco/*.h`
- 未写入 ldconfig（保留 `/opt/mujoco` 3.3.3 现有配置）；4.2.0 通过 CMake 的 RUNPATH 解析。
- `find_package(mujoco 4.2.0 EXACT CONFIG)` → `mujoco_VERSION=4.2.0`, `mujoco_DIR=/opt/mujoco-4.2.0/lib/cmake/mujoco`；最小消费者 `/tmp/mj420/consumer` 运行输出 `mj_versionString=4.2.0`, `mj_version=4002000`，`ldd` 指到 `/opt/mujoco-4.2.0/lib/libmujoco.so.4.2.0`。

## 2. 复现命令

```bash
# 1) 安装 SDK（已执行，无需重复）
sudo mkdir -p /opt/mujoco-4.2.0
sudo tar -xzf /tmp/mujoco-4.2.0-linux-x86_64.tar.gz --strip-components=1 -C /opt/mujoco-4.2.0

# 2) 干净源码 + 4.2.0 补丁
git clone /tmp/unitree_mujoco_ref /tmp/mj420/unitree_mujoco_420
cd /tmp/mj420/unitree_mujoco_420 && git checkout ace9423
git apply /home/lsqy_robot/quadruped_ros2_control/scripts/patches/unitree_mujoco_mujoco_4.2.0.patch

# 3) 测试用 config（v0.0.1 环境的值：go2/lo/domain 1/use_joystick 0；不属于补丁）
cp ~/quadruped_deps/unitree_mujoco/simulate/config.yaml simulate/config.yaml

# 4) 构建（必须在 simulate/build，程序按 exe 目录推断 config/unitree_robots 布局）
cmake -S simulate -B simulate/build -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH=/opt/mujoco-4.2.0
cmake --build simulate/build -j"$(nproc)"

# 5) 启动 Go2 viewer (WSLg X11 backend)
cd simulate/build
export DISPLAY=:0 XDG_RUNTIME_DIR=/run/user/1000
unset WAYLAND_DISPLAY
./unitree_mujoco -r go2 -n lo -i 1
```

- 必须显式 `-DCMAKE_PREFIX_PATH=/opt/mujoco-4.2.0`：机器上还有 `/usr/local/lib/cmake/mujoco`(3.3.5) 和 `/opt/mujoco`(3.3.3)+ldconfig；加前缀后 `CMakeCache.txt` 明确是 `mujoco_DIR:PATH=/opt/mujoco-4.2.0/lib/cmake/mujoco`。`simulate/CMakeLists.txt` 自己追加 `/opt/unitree_robotics/lib/cmake` 找 unitree_sdk2（仍沿用 /opt/unitree_robotics）。
- 布局要求：`<root>/simulate/build/unitree_mujoco`、`<root>/simulate/config.yaml`、`<root>/unitree_robots/go2/scene.xml`（`main.cc` 的 `proj_dir=getExecutableDir().parent_path()`）。
- 构建日志: `/tmp/mj420/build_layout.log`（0 条 warning）；`/tmp/mj420/cmake_layout.log`。
- ldd: `libmujoco.so.4.2.0 => /opt/mujoco-4.2.0/lib/libmujoco.so.4.2.0`；`RUNPATH=/opt/mujoco-4.2.0/lib:/opt/unitree_robotics/lib`。
- **兼容 env.sh 的 LD_LIBRARY_PATH**：即使先 `source scripts/env.sh`（`LD_LIBRARY_PATH=/opt/mujoco/lib:...`），二进制仍解析到 `/opt/mujoco-4.2.0/lib/libmujoco.so.4.2.0`（4.2 的 SONAME 不同，`/opt/mujoco/lib` 里没有 `libmujoco.so.4.2.0`，ld.so 落到 RUNPATH）。实测见 `/tmp/mj420/19_check_ldpath.sh` 输出。
- `./unitree_mujoco --help` 第一行 `MuJoCo version 4.2.0`。

## 3. 编译错误与修法（全部含在一个补丁内）

第一次在 4.2.0 下 clean build 失败的 4 类错误 + 1 个按 4.2 头文件/上游语义的修正：

| # | 位置 | 4.2.0 报错 | 修法 |
|---|------|-----------|------|
| 1 | `simulate.cc:679` UpdateWatch | `MJDATA_POINTERS_PREAMBLE` 未定义（4.2.0 的 mjxmacro.h 已删除该宏，`MJDATA_POINTERS` 不再需要 `nv` 前置声明） | 删除 `MJDATA_POINTERS_PREAMBLE(m);` 及其注释（与 4.2.0 上游 simulate.cc 一致） |
| 2 | `simulate.cc:720` MakePhysicsSection | `mjOption` 无成员 `apirate`（remote API rate 被移除） | 删除 "API Rate" UI 项，保留注释 |
| 3 | `simulate.cc:1810,1875` UiEvent | `mjv_moveCamera` 在 4.2.0 少一个 `mjvScene*` 参数（新签名 `(m, action, reldx, reldy, mjvCamera*)`）；原调用多传 `&sim->scn` | 两处改为只传 `&sim->cam`（`mjv_movePerturb` 未变，保留 `&sim->scn`） |
| 4 | `simulate.cc:1997,1999,2182,2383,2839`、`simulate.h:159` | `mjWARN_VGEOMFULL` 已从 `mjtWarning` 删除（4.2.0 只有 7 个 warning，3.3.3 为 8） | 按 4.2.0 上游 simulate.cc：删除 3 处 `warning[mjWARN_VGEOMFULL]` 同步与 `warn_vgeomfull_prev_` 成员；`RenderLoop` 中改为 `if (!this->scn.status) { mju_warning("Pre-allocated visual geom buffer is full. Increase maxgeom above %d.", this->scn.maxgeom); this->scn.status = 1; }`（用 4.2.0 新增的 `mjvScene.status` 只提示一次） |
| 5 | `simulate.cc:658` UpdateInfoText | 不报错但 `mjENABLED(mjDSBL_ISLAND)` 语义过时：4.2.0 有 `mjDSBL_ISLAND`(1<<18，disable bit)，而 3.3.3 的 `mjENBL_ISLAND` 已不存在 | 按 4.2.0 上游改为 `if (!mjDISABLED(mjDSBL_ISLAND))`；Islands 信息恢复显示 |

补充说明:
- v0.0.1 使用的 `scripts/patches/unitree_mujoco_mujoco_3.3.3.patch` **不能**套到 4.2.0（context 不匹配；且 `mjENBL_ISLAND` 在 4.2.0 已删除）。setup_env 需按 MuJoCo 版本二选一打补丁。
- 4.2.0 官方 tar 自带 `lib/cmake/mujoco`，**不再需要** 3.3.3 的 `scripts/patches/mujoco-3.3.3-cmake` shim。
- `mj_version()` 签名 3.3.3 与 4.2.0 相同，都是 `int mj_version(void)`（先前消息中“签名变化”是我写错 consumer 的假设，实际不是 4.2 API 变化，已更正）。
- 其它源文件（`main.cc`, `glfw_adapter.cc`, `platform_ui_adapter.cc`, `glfw_dispatch.cc`, `joystick.cc`, `unitree_sdk2_bridge.h`）零改动即可编译；`jstest` 也构建成功。

## 4. 运行验证

### 4.1 WSLg Go2 窗口 + 只读 lowstate 探针 (PASS)

证据目录: `/tmp/mj420/verify/window/`

运行命令（脚本 `/tmp/mj420/15_run_go2_gui.sh`）: `DISPLAY=:0 XDG_RUNTIME_DIR=/run/user/1000`、`unset WAYLAND_DISPLAY`，`./unitree_mujoco -r go2 -n lo -i 1` (cwd=`.../simulate/build`)。

- 窗口: `xdotool` 按 PID 匹配到 `wid=6291463`，title `MuJoCo`；`xwininfo`: `Absolute upper-left X: 2006`, `Y: 141`, `Width: 1706`, `Height: 960`, `Map State: IsViewable`。
- 进程: 33s 内存活，CPU 35.8%，RSS 378 MB；`sim.log` 98 行，0 条 warning/error/fail。
- 探针 `/home/lsqy_robot/quadruped_deps/verification/lowstate_probe/build/lowstate_probe 12 1 lo`: rc=0；12s 收到 `10664` 条 `rt/lowstate`（约 889 Hz）；`foot_force` 从 `[31,31,42,42]` 稳定到 `[33,33,40,40]`（总 ~146 N ≈ Go2 自重）；`rpy=[0.000,-0.036,0.000]`；`q[0..3]=[-0.004,0.716,-1.325,0.004]`。
- `sim.log` 开头 `MuJoCo version 4.2.0` / `Mujoco data is prepared` / `selected interface "lo" is not multicast-capable: disabling multicast`（与 3.3.3 相同，无异常）。
- 窗口验证后进程由 SIGTERM 结束（rc=143，属正常）。

（注: `ss -lunp` 中没有 `unitree_mujoco` 监听行，见 `ss_while_running.txt`；CycloneDDS 的 socket 归属 PID 不可见/为连接态，不作为证据；lowstate 探针收到 889Hz 数据才是 DDS 连通的直接证据。）

### 4.2 4.2.0 仿真器 + 现有 ROS2 控制栈 端到端 FSM 测试 (PASS)

- ROS2 侧: 沿用 lead 启动且一直运行的 v0.0.1 构建（`install/`，3.3.3 时代编译产物），仅通过 DDS 通信：
  `ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false`
  (`ros2_control_node` + `joint_state_broadcaster` + `imu_sensor_broadcaster` + `unitree_guide_controller` 均 active，ROS domain 0，RMW=rmw_fastrtps_cpp)。
- 4.2.0 仿真器: `/tmp/mj420/unitree_mujoco_420/simulate/build/unitree_mujoco -r go2 -n lo -i 1`（DDS domain 1/lo）。脚本 `/tmp/mj420/16b_run_e2e.sh` + `/tmp/mj420/e2e/fsm420b.py`。
- 证据: `/tmp/mj420/e2e/{fsm_test.log,timeline.txt,control_transitions.log,sim.log,xwininfo.txt,xwininfo_after.txt}`。

实测 FSM（全部成功，控制器日志 8 次切换）与物理量：

| 阶段 | qdot avg | rpy | odom/位置 |
|------|---------|-----|----------|
| PASSIVE (起始) | 0.000 | (0,-0.104,0) | pos=(-0.053,0.0,0.117) |
| FIXEDSTAND (恢复) | 0.006 | (0,-0.033,0) | pos=(-0.034,0,0.386), Δz=+0.269 |
| TROTTING settled | 0.004 | (0.007,0.005,0) | pos=(-0.003,-0.006,0.395) |
| TROTTING 2.5s, ly=0.20 | 1.795 | (-0.021,-0.003,0.002) | pos=(0.281,0.04,0.396)，**Δ=(+0.284,+0.046,+0.001) m** |
| FIXEDSTAND (after trot) | 0.002 | (0.005,-0.032,0.044) | pos=(0.274,0.037,0.387) |
| PASSIVE (final) | 0.001 | (-0.001,-0.104,0.076) | (collapse) |
| FIXEDSTAND (final) | 0.006 | (0,-0.033,0.079) | pos=(0.265,0.038,0.386) |

- 状态转换序列（`/tmp/v001_control.log` 新增 8 行，时间 1798237801–1798237829）:
  `fixed down→passive → passive→fixed down → fixed down→fixed stand → fixed stand→trotting → trotting→fixed stand → fixed stand→passive → passive→fixed down → fixed down→fixed stand`
- 整个 E2E 36s，仿真器存活至结束（35s，37.5% CPU，RSS 378 MB），`sim.log` 无 warning/error。
- 结论: MuJoCo 4.2.0 版 unitree_mujoco 与 v0.0.1 的 ROS2 控制栈（DDS domain 1/lo）兼容；PASSIVE→FIXEDSTAND→TROTTING 行走→回 FIXEDSTAND 均正常，前进 0.284 m / 2.5s。

### 4.3 启动瞬态观察（如实记录，未复现为 4.2.0 回归）

- 第一次 E2E（`/tmp/mj420/e2e_attempt1/`）: 在控制器已处于 `FIXEDSTAND` 时重启 4.2.0 仿真器，基线快照时机器人已倒地（rpy=(+3.142,0,-3.141)、odom z=0.016、x=-0.677），之后 q 仍跟随固定站姿目标（0.67/-1.30）。这次测试没有进入 trot；其后的 FSM 切换因我第一版命令序列少了二次 `command=2`（FIXEDDOWN 需在 percent_≥1.5 时看到 command=2 才转 FIXEDSTAND）而未按预期转换，已修正。
- 重测: 从 FIXEDDOWN 启动并持续 10s: 直立 (rpy≈0、z=0.126、q=1.26/-2.74)；从 FIXEDSTAND 启动，间隔 10s 与 30s 各一次: 均正常站立 (z=0.392–0.394、rpy≈0、q≈0.70/-1.33、foot_force 33/41)。(日志: `/tmp/mj420/diag_watch_fixedstand_last/`，两次 watch 见终端记录)
- 结论: 不能把第一次倒地认定为 4.2.0 物理回归（相同操作 2 次复测均正常）；推测是仿真器刚起来时 DDS lowcmd 发现/首个命令到达前的瞬态导致无法从初始姿态稳稳站起。**操作建议**：先启仿真器再启控制栈（控制栈默认 PASSIVE），或重启仿真器后先发 `command=1`(PASSIVE) 再走 `PASSIVE→FIXEDDOWN→FIXEDSTAND`；避免在控制栈停在 FIXEDSTAND 时热重启仿真器。v0.0.1 的文档流程正是先启 sim 再启控制栈。
- E2E 成功那次开头也先 `command=1`（PASSIVE）复位，之后按 lead 的 `to_fixed_stand` 序列（0.6s cmd2 → 2.5s 0 → 0.7s cmd2 → 2.8s 0 → 0.3s 0）成功恢复并行走。

## 5. Go2 模型兼容性与物理语义对比（离线、无 DDS、无窗口）

探针: `/tmp/mj420/model_probe/probe.cc`（同一份源码分别用 `/opt/mujoco-4.2.0` 与 `/opt/mujoco` 编译），场景 `unitree_robots/go2/scene.xml`，零控制 3000 步（6s 被动跌落）。日志: `/tmp/mj420/probe_420.log`, `/tmp/mj420/probe_333.log`。

- `mj_loadXML` 两者 `err_buf=""`：4.2.0 对 Go2 模型**无任何 compile warning / warning 归零**。
- 模型统计完全一致: `nq=19 nv=18 nu=12 nbody=18 ngeom=57 njnt=13 nsensor=45 nsensordata=56 nkey=1`；touch 传感器索引一致（FL=53, FR=52, RL=55, RR=54；imu_quat adr=36）。
- 关键 option 差异（Go2 XML 未显式设置这些项，取库默认）:
  - `ccd_iterations` 默认 **3.3.3=50 → 4.2.0=35**；`ccd_tolerance` 同为 1e-6。
  - 4.2.0 新增 `mjOption` 字段: `sleep_tolerance=0.001`, `fricmix=0`, `solmix=0`, `disableactuator=0`, `sdf_iterations=10`, `sdf_initpoints=40`（3.3.3 无这些字段）。
  - 相同: `timestep=0.002`, `integrator=0(Euler)`, `cone=1(elliptic)`, `jacobian=2(sparse)`, `solver=2(Newton)`, `iterations=100`, `tolerance=1e-8`, `impratio=100`, `gravity=-9.81`, `o_margin=0`, `noslip_iterations=0`, `enableflags=0x0`, `disableflags=0x0`。
- 6s 被动跌落轨迹（零 ctrl 从初始站姿倒下）几乎一致:
  - t=6s base z: 4.2.0 `0.077110` vs 3.3.3 `0.077110`；打印到 1e-6 的 qpos 逐项相同。
  - touch 力最大差约 0.003 N（如 t=1s: 10.384 vs 10.381；max_touch 157.460 vs 157.459）。
  - t=3–6s `ncon=9, nefc=55` 相同；`d->warning` 两者全 0（4.2.0 7 槽、3.3.3 8 槽）。
  - 结论: 对 Go2 场景，4.2.0 与 3.3.3 的模型解析/被动接触物理语义在数值误差内一致。ccd_iterations 默认变化是唯一的全局默认差异，当前场景未观察到影响；如要求 v0.0.1 轨迹严格可复现，可显式在模型 `<option>` 设置 `ccd_iterations="50"`。

### UI 层 4.2.0 差异（非阻塞，未在本补丁扩展）
- 嵌入的 `simulate.cc` 是 3.3.x 时代版本: 4.2.0 新增的 Physics 项（`Sleep Tol`/`FricMix`/`SolMix` 等）没有 UI 控件；仍显示已废弃的 `SDF Init` 和旧范围的 `SDF Iter`（4.2.0 的 `sdf_initpoints` 已 ignored、`sdf_iterations` 上限 3）。
- 本补丁坚持最小改动，未同步这些 UI 项；对 Go2 运行无影响。若要 UI 完全对齐 4.2.0，可后续从 4.2.0 上游 simulate.cc 移植 MakePhysicsSection。

## 6. 遗留风险与建议

1. **只实测了 Go2**（scene.xml + scene_terrain.xml 未跑、其他机器人未测）；其他模型可能有 4.2 新 warning/行为差异。
2. **启动瞬态**: 见 §4.3；建议 setup_env/docs 的流程固定为“先 sim 后 control stack，或先 PASSIVE”。这不是 4.2 特有（未在 3.3.3 验证同一热重启场景）。
3. **补丁互斥**: 3.3.3 补丁不能用于 4.2.0；4.2.0 补丁不能用于 3.3.3（`!mjDISABLED` 在 3.3.3 不存在 mjDSBL_ISLAND；且 `scn.status`/`mju_warning` 也不存在于 3.3.3）。setup_env 需按版本选择。
4. **全局默认 ccd_iterations 50→35**：Go2 场景未观察到差异；对依赖 CCD 的场景需回归。
5. **安装/路径**: 4.2.0 仅通过 RUNPATH 解析，没有写入 ldconfig；若二进制被移动（脱离 `simulate/build` 布局）或链接缺 rpath，需要 `LD_LIBRARY_PATH=/opt/mujoco-4.2.0/lib` 且显式传 `CMAKE_PREFIX_PATH=/opt/mujoco-4.2.0`（否则 `/usr/local/lib/cmake/mujoco` 3.3.5 会被找到）。`/usr/local` 的旧 SDK 仍在，不要依赖默认搜索。
6. `jstest` 已编译但未运行；手柄/joystick 路径未测；键盘/鼠标拖动相机只做了编译验证（`mjv_moveCamera` 两处修改），未做 GUI 交互测试。
7. WSLg 仅验证 X11 后端（`DISPLAY=:0`、unset `WAYLAND_DISPLAY`）；未验证原生 Wayland。
8. 未验证 `mjv_updateScene` 在 4.2 渲染器下的长期稳定性/性能回归：本次 35s 运行 CPU 35.8%、窗口可见、无 Glfw/渲染 warning；未做长时间 soak 或截图对比。
9. 3.3.3 的 `scripts/patches/mujoco-3.3.3-cmake/README.md` 描述内容对 4.2.0 不适用（4.2.0 tar 自带 CMake config）。

## 7. 证据文件索引

| 内容 | 路径 |
|------|------|
| 补丁（仓库） | `/home/lsqy_robot/quadruped_ros2_control/scripts/patches/unitree_mujoco_mujoco_4.2.0.patch` |
| 补丁副本 / 临时副本 | `/tmp/mj420/unitree_mujoco_mujoco_4.2.0.patch` |
| 安装验证 consumer | `/tmp/mj420/consumer/{CMakeLists.txt,main.cc,build/...}`, `/tmp/mj420/consumer_cmake.log`, `consumer_ldd.log`, `consumer_run.log` |
| clean apply + fresh build | `/tmp/mj420/verify_apply/`, `/tmp/mj420/verify_apply_cmake.log`, `/tmp/mj420/verify_apply_build.log` |
| 首次/二次编译日志 | `/tmp/mj420/build_round1.log` (失败), `/tmp/mj420/build_layout.log` (成功, 0 warning) |
| CMake / ldd / --help | `/tmp/mj420/cmake_layout.log`, `/tmp/mj420/ldd_layout.log`, `/tmp/mj420/help_layout.log` |
| GUI+lowstate 证据 | `/tmp/mj420/verify/window/{sim.log,timeline.txt,xwininfo.txt,window_geometry.txt,window_tree.txt,lowstate_probe.log,ps_while_running.txt,ss_while_running.txt,xwininfo_after_hold.txt}` |
| E2E 成功证据 | `/tmp/mj420/e2e/{fsm420b.py,fsm_test.log,timeline.txt,control_transitions.log,sim.log,xwininfo.txt,xwininfo_after.txt}` |
| E2E 第一次失败记录 | `/tmp/mj420/e2e_attempt1/` |
| 启动瞬态复测 | `/tmp/mj420/diag_watch_fixedstand_last/{sim.log,probe_early.log}` (+ 终端记录) |
| 模型/物理对比 | `/tmp/mj420/model_probe/probe.cc`, `/tmp/mj420/probe_420.log`, `/tmp/mj420/probe_333.log` |
| env.sh LD 兼容性验证 | `/tmp/mj420/19_check_ldpath.sh` 输出 |
| 脚本 | `/tmp/mj420/{03_install_mujoco.sh,08_build_layout.sh,10_gen_patch.sh,11_verify_patch_apply.sh,15_run_go2_gui.sh,16b_run_e2e.sh,17_watch_start.sh}` |

## 8. 写入范围声明

- 仓库内仅新增 `scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`（untracked，未 commit）。仓库里另外出现的 `conan/`, `tests/`, `pytest.ini`, `scripts/run_tests.sh` 等为其他 teammate 的改动，不属于本任务。
- `/opt/mujoco-4.2.0` 由本任务新建；未改动 `/opt/mujoco`、`/opt/unitree_robotics`、`~/quadruped_deps`、`scripts/setup_env.sh` 或仓库其它文件。
- 所有实验文件在 `/tmp/mj420` 与 `/tmp/unitree_mujoco_420_build`（lead 早先的 build 目录未改）。
