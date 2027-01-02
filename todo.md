# TODO — v0.0.6 未完成 / 未解决问题

- 对应版本：`v0.0.6`（2026-12-27）
- 当前状态机：[docs/state_machine/README.md](docs/state_machine/README.md)（3 状态 + RL 内部
  `stand_up → locomotion` + StandUp Action）
- 当前验证记录：[docs/validation/v0.0.6/README.md](docs/validation/v0.0.6/README.md)
- 当前架构/槽位/验证边界：[controllers/rl_quadruped_controller/README.md](controllers/rl_quadruped_controller/README.md)
- 智能体接手：[AGENTS.md](AGENTS.md)

> 本清单只列当前版本仍开放/未验收的事项。已解决内容与更早版本资料由 git 历史保存，不在
> 当前工作树重复保留。

## 1. StandUp Action / RL stand_up phase / 3 状态 FSM

- [ ] **真实摔倒 / 任意极端姿态未系统验收**：当前只有 keyframe 注入的随机摔倒演示
  （3 个公开 + 8 个补充样本，11/11 成功，默认门限 0.35）与强制阈值 −1.5 的自动恢复环；
  **不是**随机外力/真实推倒动力学。任意侧翻/仰躺、楼梯、高台、真机均未验收。
- [ ] **Action 没有 timeout / 自动失败重试**：`auto_stand_to_rl: false`、门限长期不满足或
  stand_up 一直起不来时，goal 会一直停在 `stand_up`；无 timeout、无自动 abort/retry、无失败
  诊断。当前只能 cancel（回 PASSIVE）或 command 1/2 覆盖。
- [ ] **stand_up phase 最短 1.8 s 硬编码**（`PolicyState` `transition != RL`），不是 manifest
  可配字段；`auto_stand_to_rl` / `stand_complete_*` 来自 stand_up config。门限/窗口仅按固定
  场景与 11 个 keyframe 样本调过，未按其它策略/地面/机型调参。
- [ ] **`stand` 槽成为必需项**：无 `policy_models.stand` 的配置下 StandUp Action server 不
  启动、摔倒恢复不可用、RL 无法进入（`StateRL` 只打 warning）；其他机器人（a1/aliengo/go1 等）
  的旧 RL 配置未适配，未做兼容 fallback。
- [ ] **command 语义兼容性**：`command 3` 不再进入 RL；FIXEDDOWN `command 2` 不再去站立；
  旧 `2→2→3` 脚本/用户流程会失效。本仓库 probe、rqt、文档已改用 StandUp Action；外部脚本
  需同步。
- [ ] **Action 并发边界未全部实测**：同时只接受 1 个 goal；auto stand_up 期间新 goal 会被
  abort；goal 在 WAIT_DOWN/DAMPING 时被 cancel/command 覆盖的分支实现了，但未逐条实机走完；
  没有 preemption/替换语义。
- [ ] **`FIXEDDOWN` 仍是 PD 轨迹 / 1.8 s dwell**：`down` 槽未配置（无趴下策略）；policy DOWN
  路径未实测；PASSIVE 的 Action 安全路线会先绕 FIXEDDOWN（约 3.7 s）再站，对已经趴着的
  PASSIVE 也如此；是否要更短路径需产品决定。
- [ ] **无恢复统计 / 安全动作**：无摔倒/恢复计数、Action result 汇总、bag/指标；无看门狗、
  急停、扭矩关断；PASSIVE 的“阻尼”是软件 kp=0/kd=1，不是硬件急停。
- [ ] **`rl` 主模型替换仅验证到配置层**：stand_up 成功后固定切 `rl` 槽；换
  `policy_models.rl.folder` 的设计成立，但还没有用第二套主模型完整实跑
  “stand_up → 新主模型 locomotion”。`rl` 槽不能缺省。
- [ ] **随机摔倒演示工具限制**：`gen_fallen_pose_scene.py` 不自动检查穿地（换 seed 可用
  `--lift`）；MuJoCo `Load key` 用 `xdotool` 点窗口相对坐标 (75, 540)，依赖 WSLg/UI 布局；
  runner 用 `ROS_DOMAIN_ID=55` 并会清理残留 sim/controller；演示媒体由 Windows 端抓帧合成
  （WSLg OpenGL 下 x11grab 黑屏），均为演示工具，不是产品接口。

## 2. 摔倒检测 / 自动恢复

- [ ] **检测量单薄**：仅 `RL locomotion` + command≠1/2 时，IMU `projected_gz > −0.5` 连续
  0.4 s；无 base height / 足端接触 / 关节姿态；跳跃、爬楼、高台边缘等大姿态动作可能误触；
  阈值/去抖需按技能实测调参。只在 `RL locomotion` 检测；`FIXEDDOWN`、`RL stand_up` 中摔倒
  不触发。
- [ ] **无高度/接触门限**：stand_up gate 用 `gz ≤ −0.90` + `mean|q−q0| ≤ 0.35 rad` 持续
  0.30 s，并用 1.8 s 最短 phase 防早切；训练成功门里的高度/接触仍不可观测。
- [ ] **无恢复统计 / 无重试上限**：stand_up 失败即长期停留；无自动回 PASSIVE、告警或重试；
  无真实物理摔倒的系统测试（仅强制阈值、一次误触发观察和 keyframe 随机姿态演示）。
- [ ] **自动恢复与 Action 并发**：自动 stand_up 中调用 Action 会被 abort；PASSIVE pending 中
  Action 会加入阻尼；这些分支部分测过但未做完整并发测试。
- [ ] **`fall_recovery.enabled: false`** 只关闭自动检测；手动 StandUp Action 从 RL locomotion
  调用时仍会经过 PASSIVE 阻尼；使用者需知道。

## 3. rqt 页面（Action 版）

- [ ] **逐项实机点测不完整**：已测 PASSIVE 的 StandUp 按钮（xdotool）、action from
  FIXEDDOWN/RL locomotion、cancel；`趴下 FIXEDDOWN` 按钮、速度发送/停止、页面「停止移动/
  取消站立」的完整 UI 路径尚未逐项验证（controller 侧 cancel 已测）。
- [ ] **速度指令锁存、无 deadman/看门狗**：`/control_input` 最后值被 controller 保持；rqt
  关闭/崩溃/失联可能让狗继续按最后速度走；需要 controller command timeout 或 UI 持续重发 +
  失联清零。
- [ ] **无连续摇杆 / 无快捷键 / 无急停按钮 / 无当前 command/速度回显**；速度发送为单次
  锁存，无加速度平滑。
- [ ] **topic / namespace 写死**：`/control_input`、`/rl_quadruped_controller/fsm_state`、
  `/rl_quadruped_controller/rl_phase`、`/rl_quadruped_controller/stand_up` 都是绝对名，不支持
  多机器人 / namespace / controller 改名。
- [ ] **状态可能过期**：controller 停止/崩溃时页面保留最后状态，无在线心跳；重启后需等新
  publisher 的 transient_local/5 Hz 更新；`rl_phase` 与 `fsm_state` 两 topic 间可能短暂不同步。
- [ ] **rqt 无自动化测试**：目前只有静态契约 + 人工 xdotool 点击 + 截图；真实机器人桌面的
  插件发现/依赖未验证；`ROS_DOMAIN_ID` 需与 controller 一致（默认 0，脚本不强制设置）。

## 4. 多技能 FSM / 模型与观测

- [ ] **多技能 FSM 映射**：额外策略槽位目前只被加载（`policy_models.*`），FSM 仍只绑定
  `rl`/`stand`/`down`；接入爬楼梯、跳高台、纯盲走等技能时，需要定义 FSM 状态/command 映射/
  切换逻辑（并在 AS2-W 上验证）。
- [ ] **状态机配置化 / embodiment profile（v0.0.7 动态 DOF 之后的下一步）**：目前状态集合
  （`PASSIVE/FIXEDDOWN/RL`）+ `stand_up→locomotion` 仍是 C++ 固定逻辑；计划把 **状态节点、policy
  slot、转移条件/guard、gate 阈值、target pose、action 绑定** 放进 per-description profile YAML，
  通用 state machine/状态基类/guard 实现共用（guard 仍是注册的 C++ 代码，不 eval 任意 YAML）。
  Go2 配置作为第一个 profile；需设计与静态校验（引用不存在的 slot/状态、目标姿态长度、未知
  guard）、保持 StandUp Action / cancel / fall recovery 语义及现有 rqt/话题兼容，并在非四足
  profile 上验证。草案与边界见 [docs/embodiment_profile.md](docs/embodiment_profile.md)。
- [ ] **`lin_vel` 观测源**：旧 Estimator 删除后无 base linear velocity；`PolicyModelConfig`
  拒绝 `lin_vel/base_lin_vel`。若训练工程需要，需独立 odometry/状态源接入。
- [ ] **模型只在启动时加载**：无运行时 unload/reload/backend 切换；同一槽内切换模型需扩展
  FSM/槽位设计；其它模型 ONNX/MNN 转换未全做（目前只有 himloco 有 `.mnn`）。
- [ ] **模型 action/dof 顺序分离**：当前一个 `joint_order` 同时用于 action 输出与 dof 观测；
  若训练工程两者索引不同，需要拆分 manifest 字段。
- [ ] **策略质量 / 长时稳定性**：RL 策略未完成步态/姿态/长时耐久验收；`500 Hz × 100 帧`
  ring = 0.2 s，若训练需要 50 Hz × 100 帧（2 s）需按模型重新设计；视觉/深度观测量仅保留
  `ObservationSource`/队列抽象，未实现相机源。
- [ ] **RL 推理依赖自动化**：libtorch/onnxruntime/MNN 目前在 `~/quadruped_deps` 手工安装
  （`inference_env.sh` 可选）；setup_env 未自动安装这些可选依赖，需补脚本/CI/版本锁定。
- [ ] **500 Hz 下 CPU / 稳定性未重新基准**；`use_rl_thread: false` 同步降级路径保留但未单独
  实跑；`/joint_states.name` 顺序仍由官方 broadcaster 的 unordered_map 决定，不保证顺序。
- [ ] **统一测试入口未覆盖 RL**：RL pipeline/后端目前由 gtest + probe + 定向实测验证，尚未
  加入 pytest 自动门禁；`scripts/run_tests.sh` 为 guide 29 项 + 20 项 smoke。

## 5. AS2-W（轮足）接入

> 已有素材：官方 AS2-W URDF + STL 在 `descriptions/unitree/as2w_description/`
> （16 actuated joints = 12 腿 revolute + 4 轮 continuous；26.0 kg）。官方没有 AS2-W 的
> MuJoCo MJCF / ros2_control / SDK 示例。

- [x] [独立轮臂开门实验](docs/rsi/wheel_arm.md)支持四轮和六轴臂联动、手动点动及 OpenDoor。
  使用内置 MuJoCo、已知门几何和仿真反馈，两组保留场景已在 MuJoCo 和 Webots 复核。
- [x] [UR5 与 ABB IRB 120](docs/rsi/industrial_arms.md) 独立固定基座实验。已验证 OCS2 六轴点动、工具位姿、轨迹跟踪与停止。
- [x] [固定基座机械臂标定](docs/rsi/kinematic_calibration.md) 支持 DH、Craig MDH 和 URDF 旋量模型，已验证工具、零偏、杆长恢复及仿真控制回放。
- [ ] 标定尚缺独立实测数据。上机前需核对测量外参、编码器符号、已有零偏补偿和带载误差，单独评估回差、温漂及时间同步。
- [ ] 若将工业臂用于轮臂开门，仍需选定安装位姿、负载和末端工具，重新验证基座稳定、把手接触与退让。固定基座结果不覆盖真机。
- [ ] 轮臂后续可独立测把手定位误差和带载取消后的卸力。当前取消为停车并保持关节，
  接触时仍可能有压力。研究臂、固定支撑姿态、向前推门的结论不覆盖真机或拉门。
- [ ] **AS2-W MuJoCo 模型 + `unitree_mujoco` 接入**：基于官方 URDF 建 MJCF/scene，或采用
  训练/社区模型；验证轮地接触、碰撞、home pose、IMU 与关节/轮传感器顺序。
- [x] **动态关节数/配置驱动（v0.0.7）**：去掉 `kProprioceptiveJointCount=12`、
  `kPolicyJointCount=12` 与固定数组；关节数来自 `robot_control.yaml` 的 `joints`，manifest
  `num_of_dofs` 校验等于 `joints.size()`；观测/动作/命令与共享 `StateFixedDown`/`BaseFixedStand`
  按 N 动态分配；新增 4-DOF 合成 manifest 单测，Go2 12-DOF probe/Webots smoke 回归通过。
- [ ] **16-DOF + 轮足 action/obs**：动态 DOF 已完成，但 action 仍仅 12 类关节位置目标；
  还需要 16 维观测/动作（12 腿位置 + 4 轮速度；ONNX；参考 rl_sar 轮 kp=0/kd=1、
  action_scale=8.0，需以用户训练配置为准）；扩展观测项（轮速/接触等）与按关节组的
  command 语义（轮速度/力矩、可选 kp/kd）；见 §4 状态机配置化。
- [ ] **AS2/AS2-W 硬件接口**：官方低层用 `unitree_hg` 的 `LowCmd_`/`LowState_`，当前
  `hardware_unitree_sdk2` 用 `unitree_go`（Go2）；需要新接口、轮电机索引/模式/关节映射。
- [ ] **AS2-W xacro / ros2_control / robot_control.yaml**：description 包/launch、16 关节接口、
  `robot_pkg`、default pose、gains、commands。
- [ ] **训练技能接入**：翻身站立、爬楼梯、跳高台、纯盲走策略的导出模型（TorchScript/ONNX/
  MNN）+ manifest（joint_order、观测/历史、action scale、default pose、kp/kd、torque
  limits、wheel action 语义）；设计 FSM/skill 切换（与 stand_up→walk_natural 衔接）并在 AS2-W
  仿真/实机验证。
- [ ] **待用户提供/确认**：训练策略文件与训练配置、AS2-W MJCF/URDF 与 joint order、实机
  SDK/motor 映射；确认是否复用社区参考参数（16 DOF、obs 57、默认姿态等需与用户训练配置核对）。

## 6. Guide 控制器 / 控制安全 / 其它控制器

- [ ] **TROTTING 长时/高速侧移与转向偶发失稳**：`vy=±0.45 × 2.0 s`、`rz=±0.45 × 2.0 s` 等
  较大输入偶发倒地；同一输入不同前置动作结果不一致。当前回归只用安全包络（yaw
  `rz=±0.45 × 1.2 s`、lateral `vy=±0.35 × 1.8 s`），六个方向各自重启；需要扫参、足端滑动
  检查、跌倒检测与安全停控。
- [ ] **TROTTING→FIXEDSTAND 基座 yaw 漂移**：回站可观察到约 0.3 rad yaw 变化（FIXEDSTAND 仅
  关节位置控制，无姿态闭环）；需姿态保持或过渡平滑。
- [ ] **yaw 指令死区**：`|d_yaw_cmd| > 0.20` 才起步；`|rz| < ~0.4` 时不转向；需要文档化或
  改输入映射/阈值。
- [ ] **连续模式切换/启动瞬态**：同一组输入在不同前置模式后不稳定；FIXEDSTAND 时热重启
  unitree_mujoco 曾观察到基座初始倒地；建议先起仿真器再起控制栈（默认 PASSIVE）。
- [ ] **跌倒检测、急停与安全限位**：guide 没有姿态/高度异常自动切 PASSIVE 或停控；真实
  Go2 安全策略/急停/限位未实现。
- [ ] **未覆盖的 guide 模式**：FREE STAND、SWING TEST、BALANCE TEST 与前进/后退/侧移/转向
  只测小/中等输入、短时；极限输入、长时间耐久、重复进入/退出未验证。
- [ ] **Executor/CPU**：已默认 SingleThreadedExecutor（线程 45→22），但 CPU 基本持平；1000 Hz
  更新线程、unitree_mujoco 与 robot_state_publisher 是主要开销（500 Hz 下未重新基准）。
- [ ] **DDS 回调/线程安全**：`HardwareUnitree` lowstate/highstate 回调与 read()/write() 无锁
  访问；`CtrlInterfaces::control_inputs_` 订阅回调写入、更新线程读取；需要锁/原子快照/双缓冲；
  SIGINT 停栈偶发 CycloneDDS 断言。
- [ ] **断连/过期数据/健康状态**：无仿真器未启动、状态超时、连接断开处理；`read()` 始终 OK，
  可能用旧状态或零值；需要超时检测与安全行为。
- [ ] **Go2 写死假设**：12 电机、4 足力、IMU 字段、关节顺序写死在硬件接口/FSM；多机型需
  profile 化。
- [ ] **初始化/清理、键盘体验、参数/建模**：`HardwareUnitree::on_init()` 两次调用基类；
  `CtrlInterfaces::clear()` 未清 odometer 接口；键盘松键后速度保留（空格归零）、10 kHz 轮询、
  转向死区；stand_pos 等参数依赖默认值；foot_force/odometer 接口未被消费。
- [ ] **其它控制器/机型/真实部署**：OCS2 依赖/构建/推理未安装未验收；Isaac Sim 未验证；Go1/A1/Aliengo/B2/Lite3/X30/Cyberdog/MagicDog/ANYmal C 描述
  未接入 MuJoCo；真实 Go2 网络/domain/安全/急停/现场未验证；验证脚本为 Go2 专用。

## 7. 测试、工程化与 Conan 边界

- [ ] **无 CI 门禁**：`tests/` + `run_tests.sh` 29 项（约 4–5 分钟，需 WSLg）；未接 GitHub
  Actions；无 C++ 单元测试/静态检查/覆盖率门禁。CI 也需覆盖干净 Ubuntu/WSL 安装、Conan 缓存、
  故障注入、长时耐久、内存/CPU 泄漏、CPU 负载扰动。
- [ ] **测试覆盖边界/隔离**：集成测试只覆盖正常路径与小/中等输入；trot 六方向各自重启仿真
  规避状态敏感性（不是连续稳定证明）；单实例限制（Unitree domain 1；测试 domain 43；
  verify domain 42）；无自动波形/报告生成。
- [ ] **平台覆盖窄**：只在 x86_64 WSL2 + WSLg + 本机 GPU 工作；ARM64、原生 Ubuntu、Docker、
  不同 WSLg/GPU 未验证；`rosdep` 不完整（Conan 包非 rosdep key）。
- [ ] **构建入口**：`scripts/build.sh` 构建当前 12 个 ROS2 包（含 rqt_rl_fsm_control、
  `webots_quadruped_hardware` 与 `g1_description`；v0.0.8 新增 G1 description）
  webots_quadruped_hardware）；仓库根
  直接 `colcon build` 仍因缺 OCS2 等可选依赖失败；需 colcon preset/按仿真器拆 workspace。
  测试覆盖的 29 项 pytest 与 20 项 smoke 仍为 guide 回归。
- [ ] **Conan 边界**：只覆盖 `mujoco/4.2.0` 与 `unitree_sdk2`（含 bundled CycloneDDS）；
  `unitree_mujoco` 仍是外部 pinned 源码 + 补丁，非 Conan 包；仅 Linux x86_64；无干净镜像/CI
  验收；旧 `/opt`、`/usr/local` 文件与 ldconfig 配置残留；`build/conan` 含绝对缓存路径；
  lock 只锁 recipe revision；控制器进程不可用 `rmw_cyclonedds_cpp`；CMakeLists 仍带 `/opt`
  fallback，需 gate/删除。
- [ ] **MuJoCo 4.2.0 维护**：补丁由本仓库维护；默认 `ccd_iterations` 35 vs 50 未做长时/高动态
  对比；unitree_mujoco UI 仍是 3.3 时代；只验证 Go2 + 默认 `scene.xml`；无 Xvfb/EGL
  offscreen 自动截图/视频方案。
- [ ] **文档/发布**：子包 README 仍有上游 `~/ros2_ws`/Jazzy 描述；无正式 tag/
  GitHub Release；无硬件接口/控制器单元测试；代码变化后需重跑并更新
  `docs/validation/v0.0.6/`（当前无自动报告生成）。

## 8. Webots 接入（v0.0.9 base 物理修复；v0.0.10 v13 + 仿真时间选择；详细见 `hardwares/webots_quadruped_hardware/README.md`）

- [x] v0.0.7 最小适配：`webots_quadruped_hardware`（`WebotsGo2System`，继承
  `webots_ros2_control::Ros2ControlSystemInterface`）、`xacro/webots_control.xacro`（`WEBOTS=true`）、
  Go2.proto 模板 + 最小 world + launch；`setup_env.sh` 装 ROS webots 包；`build.sh` 12 包。
- [x] **v0.0.9 base 物理接入修复（关键）**：旧 proto 的 Physics 在 `trunk` 子 Solid、顶层 Robot 无
  Physics → Webots 把 base 固定在静态环境（腿动、odometer z 恒 0.350、`vx` 无位移）。现在
  Robot 自身带 boundingObject+Physics（6.921 kg），拆掉 trunk Solid 外壳，IMU/GPS/关节直接挂在
  Robot 下；旧“仅 smoke”其实只是原地动腿。修复后（**旧权重**）PASSIVE 倒地 z≈0.047–0.058，
  StandUp 恢复，`vx=0.5` 3 s body-frame 前进 0.546 m、停止后仍 rl/locomotion、无 warning。
- [x] **odometer**：Robot 上 `GPS { name "odometer" }` → `WebotsGo2System` 导出 `position.x/y/z`、
  `velocity.x/y/z`（世界系位置/差分速度，与 MuJoCo 同名）；xacro 同步；`odometer_log:=true`
  （launch 参数）1 Hz DEBUG 打印；smoke 用它检查位移。`imu_link` 改成非物理子节点（避免游离质量）。
- [x] **smoke 扩展**：`scripts/run_webots_smoke.sh` + `scripts/tools/webots_control_probe.py`：
  StandUp → 等 rl/locomotion → `vx=0.5` 8 s → 零指令 1.5 s → IMU yaw 投影 odometer 检查 body +x
  位移（>0.15 m）→ 状态仍 rl/locomotion；`odometer_log:=true`；`build/webots_smoke/{webots_launch,
  standup_action,walk_probe}.log`。旧权重 3 s 实测 PASS（0.546 m）；**当前 walk_natural v13 8 s
  PASS（默认 sim time：body_x 1.523 m、dist 1.523 m；墙钟回退 1.598 m）**。
- [x] **PS5 on Webots**：`run_ps5_joystick.sh --webots [--webots-gui]` 自动检测/启动 Webots 栈 +
  Windows HID bridge + WSL node；合成 UDP 实测 L2+X 状态切换完整通过（PASSIVE→StandUp→RL→
  FIXEDDOWN→StandUp→RL→L2+O→PASSIVE）；`--webots` 启动/`Ctrl+C` 清理无残留。
- [x] **GUI 可见性修复**：旧 `go2_webots.wbt` Viewpoint 朝向背对原点，导致窗口/场景树正常但 3D 区
  只有天空、看不到 Go2；已改 Viewpoint（朝向原点）+ `follow "go2"`，窗口截图确认 PASSIVE 倒地
  与 StandUp 后都清晰可见/居中；`--webots` 默认 GUI（`--webots-headless` 无窗口）。
- [x] **启动可靠性**：spawner `--controller-manager-timeout 120 --service-call-timeout 60
  --switch-timeout 30`，smoke 等 Action 180 s；`run_webots.sh`（默认 GUI，`--headless`,
  `--odometer-log`）；`gui:=true` 启动通过（3 controllers active / Action ready，未点测 GUI 行走）；
  `unitree_guide_controller` 可 `Configured and activated`（未做运动验收）。
- [x] **仿真时间选择（v0.0.10）**：launch 参数 `use_sim_time`——MuJoCo 默认 `false`（墙钟，无 `/clock`），
  Webots 默认 `true`：运行时 world 追加 `Ros2Supervisor`，启动 `webots_ros2_driver/ros2_supervisor.py`
  （`/Ros2Supervisor/clock`→`/clock`；`ipc://1234/Ros2Supervisor`），driver/controller_manager
  `use_sim_time=true`。`PolicyState` 50 Hz 采样改由 500 Hz controller 时间戳驱动（去 sampler 线程，
  仅 inference worker），`RlQuadrupedController` StandUp feedback elapsed 用 `rclcpp::Time`；
  FIXEDDOWN dwell、stand gate、fall recovery 的 tick 计数随仿真时间。验证（2026-12-29）：Webots
  默认 sim time smoke PASS（`Time source: simulation`；stats updates/sampled/inference =
  500/50/50 Hz sim；body_x 1.523 m）；`WEBOTS_USE_SIM_TIME=false` 墙钟回退 PASS（1.598 m；
  updates≈382–413 Hz wall、sampled/inference≈50 Hz wall）；PS5 L2+X 全流程（StandUp→RL→FIXEDDOWN→
  再 StandUp→PASSIVE）在 sim time 下 PASS；MuJoCo wall 默认回归 PASS（500/50/50 Hz wall；
  6 s body_x 1.999 m）；静态 20、colcon 45。`run_webots.sh use_sim_time:=false` 回退；PS5 wrapper/
  smoke 认 `WEBOTS_USE_SIM_TIME=false`；MuJoCo `use_sim_time:=true` 需外部 `/clock`。
- [ ] **仿真时间待验证**：`mode:=fast`、自动摔倒恢复、StandUp cancel、`unitree_guide_controller`
  在 sim time 下未复测；低命令 vx=0.4/0.3/0.2 数值是切换前 wall 测得；PS5 node 的 UDP 超时、
  smoke/probe 的等待/按键窗口仍墙钟；Isaac Sim 本仓库未接入（接入约定默认 `use_sim_time:=true`）。
- [ ] **仿真时间集成边界（合并前已知，不阻塞）**：PS5 wrapper 墙钟回退（`WEBOTS_USE_SIM_TIME=false`）
  未单测（smoke 墙钟回退已 PASS）；MuJoCo `use_sim_time:=true` 未测（launch 仅透传，需外部
  `/clock`）；`PolicyState` 同步推理 `use_rl_thread=false` 路径未复测；rqt 在 sim time 下的
  Action/feedback 时间显示未复测；PS5 node/probe 的 `header.stamp` 仍墙钟（controller 目前不消费
  stamp、无 stale timeout）；演示视频为切换前 wall 模式 v13、未重录；smoke 的 8 s 命令窗仍是
  墙钟秒（sim time 下约 6 s 仿真时间）。
- [ ] **未验证的控制**：`vy`/`rz`、自动摔倒恢复、随机摔倒演示、StandUp cancel/abort、
  `mode:=fast`、长时稳定性/不同地面摩擦、与 MuJoCo 数值等价性。
- [ ] **模型/物理未调参**：Go2.proto 来自 URDF（calf `maxTorque 35.55` vs 训练 45.43 不一致）；
  初始姿态/高度、摩擦/接触、torque PD `tau = effort + kp(q_des−q)+kd(dq_des−dq)` 未对齐 MuJoCo/真机；
  速度用位置差分（2 ms，噪声未评估）；初始保持 kp=40/kd=2 是经验值。
- [ ] **接口子集**：12 关节 + IMU + GPS odometer；无 foot_force/相机/激光；无通信超时/健康检查/
  `on_error` 安全停止。
- [ ] **工具化/依赖**：Webots R2025a 本体需单独安装、版本未锁；Windows 侧 Webots/TCP 未适配；
  `scripts/run_webots_smoke.sh` 为手工 headless smoke（非 pytest/CI 门禁）；运行时占端口 1234/
  `/tmp/quadruped_webots_go2`、默认 ROS domain 0，不能与 MuJoCo 栈并行。
- [ ] **世界与场景**：仅平地 world + Go2；无楼梯/高台/障碍/随机姿态/推倒、无视觉/雷达、无媒体。
- [ ] **文档/验证**：`docs/webots.md`、包 README、hardwares §3.5、quickstart §8、troubleshooting、
  AGENTS、build_test、tests README 已更新；尚无独立版本化 validation 记录/录屏。

## 9. G1 29-DoF 人形（v0.0.8 passive-only；详细见 `descriptions/unitree/g1_description/README.md`）

- [x] **最小接入（passive-only）**：新增 `descriptions/unitree/g1_description`（官方 unitree_ros
  29-DoF URDF + 35 个被引用 STL 子集、xacro/ros2_control、`robot_control.yaml`）、
  `hardware_unitree_sdk2/HardwareUnitreeG1`（`unitree_hg` LowCmd/LowState，29 关节 + IMU）、
  RL 控制器 `passive_only: true`（不加载策略、仅 PASSIVE、忽略 command/StandUp）与
  `scripts/run_g1_passive.sh`。2026-12-27 MuJoCo smoke（eth4）：3 controllers active、
  `fsm_state=passive`、`/joint_states` 29 个非零关节位置、IMU 有效；PASSIVE 下逐步倒地（预期）。
- [ ] **G1 策略/动作/观测语义**：`passive_only` 之外还没有 G1 模型、观测项（如 base linear
  velocity/足接触/高度）、动作组/增益/限幅；需要加入 G1 的 stand/balance/walk/whole-body 策略、
  manifest 与状态机 profile（`docs/embodiment_profile.md` 仍是设计稿）。
- [ ] **G1 站立/平衡/行走**：PASSIVE 无刚度，会倒；没有自动弹力带、没有 fall recovery/StandUp；
  姿态安全、倒地检测、限制、控制频率等均未验证。
- [ ] **变体/硬件**：只支持 29-DoF（无 hand）；23-DoF、带 Dex3/Inspire 手、Webots G1、真机均未接入；
  `LowState` CRC 未校验（sim 的 G1Bridge 不填）；`mode_pr=0`、`mode_machine` 从 LowState 取。
- [ ] **WSL/DDS 坑**：`unitree_hg::LowState_` 2092 B 在 `lo` 上跨进程收不到（Go2 1180 B 正常）；
  `run_g1_passive.sh` 自动选 default-route 网卡（本机 `eth4`）并导出 `G1_DDS_INTERFACE`；如换机器/
  换网卡需确认 `ip -br addr`；这属于 WSL/CycloneDDS 传输限制，不是 state 读取逻辑。
- [ ] **测试**：只有 `test_g1_passive_description_contract` 静态契约；G1 运行态无 pytest/CI；
  gtest 未覆盖 `HardwareUnitreeG1` 映射。`docs/embodiment_profile.md` 需随后续 FSM profile 更新。


## 10. Go2 主运动模型 walk_natural（v0.0.8 接入；当前权重 v13，2026-12-29 整体替换）

- [x] **部署（v0.0.8 起）**：`walk_natural` 的 `rl.folder` 接入，`stand=stand_up` 不变。
  **2026-12-29 整体替换为 v13（ckpt iter 11743；SHA 23108644…）**：`exported/policy.pt` actor
  与 final ckpt 完全一致 → `pytorch/walk_natural/walk_natural.pt` + ONNX（`walk_natural.onnx`，
  SHA e2c17d17…）；旧 walk_natural 权重已覆盖、不保留。ONNX/TorchScript max diff 3.05e-5；
  MuJoCo v13 6 s body_x 2.018 m（~0.336 m/s）、无跌倒（v0.0.10 时间源重构后 wall 回归 1.999 m）；
  IsaacLab 平地 0.511 m/s（100%/100%），后大腿峰峰值 32.93/33.29°（v11 57.57/58.52，−43%）；静态 20 通过。
- [x] **Webots v13 smoke（8 s）**：`run_webots_smoke.sh` 的 walk 窗口从 3 s 改为 8 s 后 PASS
  （StandUp 成功，默认 sim time：body_x 1.523 m、dist 1.523 m、状态仍 rl/locomotion；墙钟回退
  1.598 m）。PS5 控制视频（L2+X→行走→FIXEDDOWN→再起立）见 `docs/validation/v0.0.10/`。
- [ ] **Webots 低命令/长时**：一次连续测试里 vx=0.4/0.3/0.2（各 6 s，切换 sim time 前 wall）
  body_x=0.737/0.125/−0.306 m，vx=0.2 仍出现后退；目前只用 vx=0.5 验收/演示。真机、长时耐久、
  横向/转向闭环未验收；
  v13 的 MuJoCo 速度（0.336 m/s）低于 IsaacLab 评估（0.511 m/s），未做速度标定；probe 用
  `vx=0.5`，更低命令/零速周边与 v13 摔倒恢复未测。
- [ ] **legacy himloco**：资产未删除，仅供 `rl_inference` 后端/legacy 测试（不作为本次 walk_natural 回退）；默认已不加载。
- [ ] **replay/probe 自动化**：位移是靠 `sportmode_probe` 手工只读测量，尚未纳入 pytest/probe
  断言；`GO2-Walk-Natural` 的 IsaacLab 训练/评估不在本仓库。


## 11. 统一 `/control_input`（v0.0.8：header + command + body Twist）

- [x] `control_input_msgs/msg/Inputs` 改为 `std_msgs/Header header` + `uint8 command` +
  `geometry_msgs/Twist twist`；`header.stamp` 为命令时间戳、`frame_id="base"`。标准 body 坐标：
  `linear.x=vx`（+前进）、`linear.y=vy`（+左）、`linear.z=vz`（guide debug/OCS2；RL 忽略）、
  `angular.z=rz`（+左转/CCW）、`angular.x/y` 仅 guide FreeStand roll/pitch；旧 `lx/ly/rx/ry`
  与 `x=ly,y=-lx,yaw=-rx` 映射已删除。
- [x] RL `PolicyState` 的 `commands` 观测直接取 `[twist.linear.x, twist.linear.y,
  twist.angular.z]`；旧 walk_natural 权重（v5）曾测得 6 s base x 1.29 m；当前 v13 复测 6 s
  body_x=2.018 m、z 0.400→0.399 m、无跌倒（见 §10）；静态 20（`test_unified_control_input_contract`、
  `test_ps5_control_contract`）/gtest 45/38 通过。
- [x] 发布者：rqt（vx/vy/rz 输入框，默认 vx=0.50，header.stamp）、keyboard/joystick/
  unitree_joystick（标准轴映射，FreeStand 用 angular x/y 保留旧 roll/pitch）、probe/random demo/
  verify/harness 均迁移；guide TROTTING/BALANCETEST/FREESTAND/SWINGTEST 与 OCS2 TargetManager
  用标准轴；集成测试参数改为 vx/vy/vz/rz。
- [ ] **timestamp 目前只携带/锁存，未做 stale timeout、乱序丢弃或 watchdog**；需要时再设计
  （与现有“速度锁存无 deadman”的行为要一起定）。
- [x] guide 集成回归：`tests/test_mujoco_e2e.py` 11/11 通过（含 TROTTING 前进/后退/侧移×2/转向×2、
  FreeStand/SwingTest/BalanceTest、启动/固定站）；`tests/test_keyboard_teleop.py` 1/1 通过
  （真实 keyboard_input 节点 W→vx 前进）。全量 pytest 32 项（20 静态 + 12 集成）本轮全部分项通过。
- [ ] OCS2 输出映射（TargetManager 用 linear.x/y/z + angular.z）只通过编译，未运行（OCS2 本来
  就是未验收模块）；rqt GUI 本轮未点击，只做静态契约/文本检查。
- [ ] `docs/validation/v0.0.6` 里的 `lx/ly/rx` 为历史记录；当前工作树/新测试均为 vx/vy/rz。


## 12. PS5 DualSense 手柄控制 Go2（v0.0.8：Windows HID 桥 + WSL node）

- [x] Windows 检测到 DualSense（USB VID_054C/PID_0CE6）；WSL 无 `/dev/input`/usbipd，新增
  `scripts/ps5_bridge_windows.py`（纯 ctypes HID report 0x01）→ UDP 39876 →
  `scripts/tools/ps5_control_node.py` + `scripts/run_ps5_control.sh`；文档
  `docs/joystick/ps5_joystick_contol.md`。**`scripts/run_ps5_joystick.sh` 一键**自动起 RL 栈+Windows 桥+node
  （Ctrl+C 清理，`--no-stack/--no-bridge/--rviz/--port`），本轮实测启动/清理成功。
- [x] 映射：**L2+Cross(X) 状态相关站立/趴下共用键**（node 订阅 `fsm_state`/`rl_phase`）：
  PASSIVE/FIXEDDOWN → StandUp Action；RL（stand_up/locomotion）→ command2 FIXEDDOWN 趴下，
  FIXEDDOWN 下再按又起立；状态未知 ignore+warning。L2+Circle=PASSIVE；L2+Square=FIXEDDOWN；
  L2+Triangle=cancel StandUp；左摇杆 vx/vy、右摇杆 X=rz（标准 body frame；deadzone 0.25；
  vx/vy/rz 最大 0.60/0.40/0.60）；松杆/UDP 0.35s 超时清零 twist。
- [x] 验证：Windows 实际 HID 打开/读取 + 真实 UDP 到 WSL node；MuJoCo RL 栈上用合成 UDP：
  PASSIVE L2+X→StandUp→RL locomotion；RL L2+X→FIXEDDOWN；FIXEDDOWN L2+X→再次 StandUp→RL；
  vx=0.6 4s dx≈1.09m；L2+O → PASSIVE。静态 20 / pytest 32 通过。
- [ ] **物理按键 L2+X 还没实际按过**（自动测试用同格式合成 UDP；桥的空闲 HID/UDP 已实测）：
  初始 PASSIVE 按下应打印 `buttons=L2,Cross(X)`，node `L2+X -> StandUp Action goal`；站立后
  再按应为 `L2+X in RL / locomotion -> FIXEDDOWN (command=2, down)`；趴下再按重新 StandUp。
  若按键位/状态不符需按实测修改。
- [ ] 蓝牙模式（report 布局不同）、USB 热插拔、手柄电量/灯/震动/IMU、其它按键（R2 等）未接；
  guide 控制器无 StandUp Action（L2+O/Square 的 command 1/2 仍可用）；真机未验证。
- [ ] WSL IP 自动检测用 `wsl.exe -d Ubuntu-22.04 hostname -I`；换 distro/网络改 `--host`。
  UDP 无认证（本机 loopback/VLAN 使用）；deadman 只清 twist，不主动切 PASSIVE。
