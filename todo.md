# TODO — v0.0.1 未完成 / 未解决问题

- 对应版本：`v0.0.1`（2026-12-25）
- 已完成事项摘要：[version.txt](version.txt)
- 实测验收记录：[docs/validation/v0.0.1/README.md](docs/validation/v0.0.1/README.md)
- 说明：这里只列本轮没有做、没有验证、或做得不够好的事项；已通过 20/20 验收的
  Go2 + MuJoCo + `unitree_guide_controller` 基线不在此重复。

## 1. 下一版本优先处理：硬件接口与运行时

- [ ] **DDS 回调与控制器线程安全**：`HardwareUnitree` 的 lowstate/highstate 回调与
  `read()`/`write()` 无锁访问 `low_state_`、`high_state_`；`CtrlInterfaces::control_inputs_`
  也由订阅回调写入、控制器更新线程读取。需要锁 / 原子快照 / 双缓冲，并避免实时路径阻塞。
- [ ] **断连、过期数据与健康状态**：没有“仿真器未启动 / 状态超时 / 连接断开”的处理；
  `read()` 始终返回 OK，可能继续使用初始零值或旧状态。需要超时检测、状态上报与安全行为。
- [ ] **Go2 写死假设**：12 个电机、4 个足力、3 个传感器、IMU 字段以及关节顺序在
  `HardwareUnitree`、`CtrlInterfaces`、FSM 与 KDL 模型里被写死；适配其它机型前需要由
  `HardwareInfo` / 机型 profile 驱动。
- [ ] **初始化与清理隐患**：`HardwareUnitree::on_init()` 调用了两次
  `SystemInterface::on_init()`；`CtrlInterfaces::clear()` 没有清 odometer 接口，且 IMU
  被清空两次；需要统一资源生命周期。
- [ ] **遗留调试输出**：`Estimator.cpp` 的 `dt:` 与 `QuadrupedRobot.cpp` 的
  `robot_legs_.size(): 4` 仍是 stdout 打印，应移除或降级到 debug。
- [ ] **FSM 时序与命令语义**：下蹲/站立过渡依赖 `frequency_ * 1.2`、`percent_ < 1.5`、
  200 Hz 等固定常量；模式切换依赖重复按键和约 2 秒等待。应参数化时长，并改为显式命令
  边沿/状态机接口，避免依赖输入脉冲时序。
- [ ] **键盘遥控体验**：松键后速度保留（必须按空格归零）；`keyboard_input` 用 10 kHz
  定时器 + 字符轮询，`reset_count_` 逻辑较脆。需要按键释放归零/平滑限速并降低轮询开销。
- [ ] **跌倒检测与安全停控**：没有检测姿态/高度异常并自动切回 PASSIVE 或安全停控的逻辑；
  需配合仿真状态与真实机器人急停策略。
- [ ] **控制参数与建模质量**：`go2_description/config/robot_control.yaml` 未显式给出一套
  经过验证的站立/步态参数，仍依赖 `UnitreeGuideController.h` 中的默认 `stand_pos`；
  步态时序、增益、足端接触与 KDL 动力学实现（上游提示有时不稳定）需要系统调优。
- [ ] **未覆盖的控制器模式**：只自动验证了 FIXEDSTAND 与 TROTTING 前进；FREE STAND、
  SWING TEST、BALANCE TEST、转向、侧移、后退、跌倒恢复的稳定性均未测试。
- [ ] **传感器链路只验证了“存在”**：`foot_force` / `odometer` 状态接口由硬件导出，但当前
  控制器/广播器没有消费；足端力阈值、IMU 噪声/漂移、里程计精度与坐标系尚未验证。

## 2. 机型与仿真器适配（v0.0.1 未做）

- [ ] OCS2 控制器：OCS2 / Pinocchio 等依赖未安装、未构建、未验证。
- [ ] RL 控制器：LibTorch 等依赖与模型推理未安装、未构建、未验证。
- [ ] Gazebo Classic、Gazebo Harmonic、Isaac Sim：可选包保留，但未构建、未验证。
- [ ] 其他描述包：Go1、A1、Aliengo、B2、Lite3、X30、Cyberdog、MagicDog、ANYmal C
  均未接入 MuJoCo 验证；其 xacro、控制参数、站立目标可能需要逐台适配。
- [ ] 真实 Go2 部署：未验证网络/domain 切换、安全保护、急停与现场操作；当前只建议仿真。
- [ ] 通用验证脚本：`verify_mujoco_sim.sh` 的姿态、键位、阈值和 FSM 日志检查均为 Go2
  专用，不能直接用于新机型；需要按机器人 profile 配置。
- [ ] 复杂场景与传感器：只用默认 `scene.xml` 验证了平坦地面；LiDAR/相机、粗糙地形、
  摩擦/质量参数变化与感知控制均未验证。

## 3. 验证与工程化

- [ ] **自动验收依赖 WSLg 与手工截图**：需要 `DISPLAY` 和可见 MuJoCo 窗口；WSLg 下
  X11 `xwd`/`scrot` 为黑图，截图靠 Windows CUA 手工获取。需要无头 MuJoCo
  （Xvfb/EGL offscreen）和自动截图/视频存档方案。
- [ ] **验收时长与覆盖有限**：一次约 35 s 的固定序列，未做重复运行、参数扫描、长时间
  耐久（30+ 分钟）、内存/CPU 泄漏检查；阈值与 Go2 姿态检查写死。
- [ ] **无 CI / 无单元测试门禁**：未接 GitHub Actions 或其它 CI；没有对 xacro、
  插件描述、接口匹配、C++ 单元测试的自动门禁（本次是静态人工检查 + 端到端脚本）。
- [ ] **异常路径未测**：仿真器中途退出、DDS 断连、controller_manager 重启、话题丢失、
  重复启动等故障注入未覆盖；`verify_mujoco_sim.sh` 只验证正常路径并负责收尾。
- [ ] **平台覆盖窄**：只在 x86_64 WSL2 + WSLg + 本机 GPU 驱动下验证；ARM64、原生 Ubuntu、
  Docker/容器、不同 WSLg/GPU 驱动均未验证（MuJoCo 下载包仅 x86_64）。
- [ ] **全量构建不可用**：在仓库根直接 `colcon build` 会因缺失 OCS2/RL/Gazebo 依赖失败；
  当前只支持 `scripts/build.sh` 指定的 6 个包，需要 colcon preset 或按仿真器拆分 workspace。
- [ ] **单实例限制**：Unitree DDS 固定 domain 1，验收脚本要求系统内没有另一个
  `unitree_mujoco`；多实例/并行测试未支持。

## 4. 环境、依赖与复现

- [ ] **apt 依赖没有精确锁定**：`setup_env.sh` 会安装/升级 `controller_manager`、广播器、
  `xacro`、`rviz2` 等；没有完整版本矩阵、apt pin/快照或容器。本次升级后组合通过，但
  干净环境的可复现性尚未保证。
- [ ] **只验证“已有 ROS2 Humble 的机器”**：脚本不安装 ROS2、不配置 ROS apt 源；
  未从干净 Ubuntu 22.04 WSL 镜像做端到端安装验证。
- [ ] **外部依赖补丁需手工维护**：`unitree_mujoco` 需 `mjENBL_ISLAND` 补丁；MuJoCo
  官方二进制 tar 缺 CMake config，仓库补齐了 4 个手写 config；升级
  MuJoCo / unitree_mujoco 后需重新验证。
- [ ] **旧环境遗留**：`/usr/local` 下原有旧 unitree_sdk2 与 MuJoCo 3.3.5 未删除；虽然
  `/opt` 与 `LD_LIBRARY_PATH`/ldconfig 已优先，仍可能误用。建议后续隔离/清理或加检测脚本。
- [ ] **系统级修改无回滚**：新增 `/etc/ld.so.conf.d/00-quadruped_ros2_control.conf` 并全局
  `ldconfig`；没有 uninstall/rollback 脚本或“仅本 workspace 生效”的方案。
- [ ] **rosdep 不完整**：`unitree_sdk2`、MuJoCo 不是 rosdep key，完整仓库的
  `rosdep install` 不可用；当前依赖主要由 `setup_env.sh` 管理，需补齐 package.xml/文档。
- [ ] **强制重建/升级流程未写全**：脚本内部有 `FORCE_REBUILD=1` 等开关，README 未说明
  何时使用；没有版本升级迁移脚本。

## 5. 文档与版本管理

- [ ] **子包 README 尚未统一**：多处仍按上游的 `~/ros2_ws`、Jazzy、Gazebo 命令描述；
  只有根 README 已重写为 v0.0.1 的 WSL2/Humble 流程。
- [ ] **没有正式 release/tag/changelog**：目前是本地 `v0.0.1` 分支 commit，尚未 push、
  打 tag 或生成发布说明；`version.txt` 是本次新增的简要版本状态。
- [ ] **验收证据是时间点快照**：日志含 2026-12-25 本次运行的 PID/时间，后续代码变化后
  需重跑并更新 `docs/validation/`；尚无自动生成的报告/波形图。
