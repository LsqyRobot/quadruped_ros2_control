# 常见问题（Troubleshooting）

> 安装/启动见 [quickstart.md](quickstart.md)；构建/测试见 [build_test.md](build_test.md)；
> 硬件/通信（domain、网卡、DDS、MuJoCo 与真机兼容）见
> [../hardwares/README.md](../hardwares/README.md)。

**`ros2: command not found` / `ROS_DISTRO` 为空**
`source scripts/env.sh`（或 source `/opt/ros/humble/setup.bash` + `install/setup.bash`）。

**首次安装 / `find_package(mujoco)` 失败**
先 `bash scripts/setup_env.sh`，确认 `build/conan/conan_toolchain.cmake` 存在，再
`bash scripts/build.sh`；不要手动把 CMake 指到 `/opt` 或 `/usr/local`。修改 recipe 后
`CONAN_RELOCK=1 bash scripts/conan_install.sh` 再 `bash scripts/build.sh`。

**build cache / `/opt` 库**
`rm -rf build install log` 后重跑 `setup_env.sh && build.sh`；`env.sh` 会优先 Conan；
`ldd install/hardware_unitree_sdk2/lib/libhardware_unitree_sdk2.so | grep -E 'ddsc|mujoco'`
应指向 `~/.conan2/...`。

**`unitree_mujoco` 编译报 4.2.0 错误**
确认 `scripts/setup_env.sh` 已应用 `scripts/patches/unitree_mujoco_mujoco_4.2.0.patch`；
不要在 4.2.0 上套 3.3.3 patch。

**已有仿真器 / controller manager 找不到 / spawner “already loaded”**
`unitree_mujoco` 使用固定的 Unitree domain 1 + `lo`，同一时间只能有一个实例。清理残留：
`pgrep -af 'unitree_mujoco|ros2_control_node|ros2 launch|rqt_gui'`，确认为本次测试进程后
结束；或 `pkill -x unitree_mujoco`、`kill -INT <ros2 launch pid>`。`run_tests.sh` 与
`verify_mujoco_sim.sh` 不要并发跑。

**rqt/Action 没反应 / 状态一直 passive / 找不到 Action**
确认 controller 与 rqt/Action client 使用相同 `ROS_DOMAIN_ID`（手动默认 0）；controller
必须在 `on_activate` 且 `policy_models.stand` 存在时才有 StandUp action server；RL 只由
StandUp Action 或自动摔倒恢复进入。`fsm_state` 只有 passive/fixed down/rl；
`rl_phase` 只有 stand_up/locomotion/空。完整路由见
[state_machine/README.md](state_machine/README.md)。

**RL 从 PASSIVE 调 Action 为什么先趴下？**
启动 PASSIVE 的机器人可能仍然站着；直接对站姿跑 getup 会带倒。当前 PASSIVE（无 fall
pending）的 Action 会先走 FIXEDDOWN（1.8 s dwell）再 stand_up。FIXEDDOWN 直接调 Action
约 1.8 s；RL locomotion 调 Action 先 0.6 s 阻尼。

**`ros2 launch` 卡在 spawner 等待 `/controller_manager`**
本机偶发 FastRTPS 发现慢；清理 `/dev/shm/fastrtps_*`、`/dev/shm/sem.fastrtps_*` 后重启
controller launch；可周期性重发 `/robot_description`（`std_msgs/String`）辅助发现。不要
同时保留多个 controller launch。

**仿真器/硬件没数据，或改了 `sim_domain_id` 后收不到 LowState**
`hardware_unitree_sdk2` 的 `<param name="domain">` / `<param name="network_interface">`
与 `unitree_mujoco` 的 `-i` / `-n`（launch 的 `sim_domain_id` / `sim_interface`）必须一致；
当前 xacro 里参数是注释状态，默认 `domain=1`、`interface=lo`。真机需显式填写。详见
[../hardwares/README.md](../hardwares/README.md) §3。`controller_manager.update_rate`
与 `bridge_rate_hz` 也需一致（当前 500）。

**WSLg 截图黑屏 / 窗口看不到**
WSLg 下 `xwd`/`scrot` 对 MuJoCo OpenGL 帧缓冲为黑色，请用 Windows 侧抓窗口
（`msrdc` 的 “MuJoCo : go2 scene (Ubuntu-22.04)”）；`DISPLAY=:0`。随机演示的媒体就是用
Windows 侧抓帧合成。

**`/joint_states` 顺序不是 FL, FR, RL, RR**
controller 内部接口顺序是 FL, FR, RL, RR，但上游 `joint_state_broadcaster` 的
`joint_names_` 来自 `unordered_map`，话题里的 name 数组顺序不保证；请按 name 取值。
**不要**把 `/joint_states` 当 controller 的反馈输入（见 [../hardwares/README.md](../hardwares/README.md) §0）。

**随机摔倒演示启动失败 / 姿态弹飞**
该演示需要 WSLg + `xdotool`；`Load key` 用窗口相对坐标 (75, 540)。随机姿态写在 MuJoCo
keyframe 0 中（因为 hinge 实际角度是 `qpos − ref`，不能用 joint `ref` 设置初始角）；
如果换 seed 后穿地/弹飞，用 `--lift` 抬高基座。脚本用 domain 55，会清理残留 sim/controller，
不要与手动 rqt 栈同时运行。详见
[validation/v0.0.6/README.md](validation/v0.0.6/README.md) §6.3。

**Guide 键盘转向死区 / 长时 TROTTING / 速度锁存**
`|rz| ≲ 0.4` 时 guide 可能不转向；长时大输入 TROTTING 已知偶发失稳；键盘速度锁存，空格清零；
详见 [../todo.md](../todo.md) 与 [../tests/README.md](../tests/README.md)。

**Webots 启动失败 / 找不到 `webots` / external controller 连不上**
Webots 路径需要 **R2025a Linux 本机安装**（本机 `/usr/local/webots/webots`；`webots --version`）；
`ros-humble-webots-ros2-control` 与 `ros-humble-webots-ros2-driver` 2025.0.0（`scripts/setup_env.sh`
已加 apt 依赖）。launch 用本机 IPC（`webots-controller --protocol=ipc`），**不是** Windows
Webots/TCP；不要与 MuJoCo 栈同时跑（默认同一 `ROS_DOMAIN_ID=0`）。如果 `webots` 不在 PATH，传
`webots_bin:=/usr/local/webots/webots`。卡在 “Waiting for ... extern controller” 时检查
`webots-controller` 是否启动、`runtime_dir`（默认 `/tmp/quadruped_webots_go2`）与端口 1234 是否
被另一个实例占用；清理：`pkill -f 'webots_quadruped_hardware webots.launch.py'`、
`pkill -f webots_ros2_driver/driver`、`pkill -f '/usr/local/webots/bin/webots-bin'`。

**Webots 下机器人“只动腿”、不倒地、`vx` 不前进（odometer 不动）**
这是 v0.0.9 修复的 **base 被钉住** 问题：旧 `Go2.proto` 把 `Physics` 放在 `trunk` 子 Solid，而顶层
`Robot` 没有 Physics；Webots 会把这种子 Solid 固定到静态环境（ODE fixed joint）。现在 `Robot`
自身带 `boundingObject` + `physics`（6.921 kg），原 `trunk Solid` 外壳已拆掉（IMU/GPS/关节是
Robot 的直接子节点）。改 PROTO 时**不要**再把 Physics 移回子 Solid，也不要包回无 Physics 的
`trunk Solid`，否则又会只动腿。快速自检：PASSIVE 8 s 后 odometer z 应从 0.350 降到 ~0.05 m；
`bash scripts/run_webots_smoke.sh` 会检查 `vx=0.5` 的 body-frame 位移（应 >0.15 m）。

**Webots 下 IMU 全 0 / 提示 `requires a 'physics' field`**
`InertialUnit`/`Gyro`/`Accelerometer` 以及 `RotationalMotor` 的父 Solid 必须有 Physics；现在它们
直接挂在物理 `Robot` 下。别把设备放到无 Physics 的 Solid 里。`/imu_sensor_broadcaster/imu` 可用
`ros2 topic echo ... --qos-profile sensor_data` 查看。

**Webots 下机器人瘫倒/站不起来或报 motor torque exceeds maxTorque**
`WebotsGo2System` 用 `tau = effort + kp*(q_des−q) + kd*(dq_des−dq)` 通过 `wb_motor_set_torque`
输出并钳位到 `wb_motor_get_max_torque`；控制器从 PASSIVE 出发，用 StandUp Action 才能站起
（`/control_input` 的 command 3 不进入 RL）。IMU orientation 必须有效，否则 gate 不满足。
v0.0.9 已实测 RL StandUp、`vx` 前进/停止 与 PS5 L2+X；guide 控制器可加载为 active（未做运动
验收）。本机 updates 略低于 500 Hz（实测约 390–422）属 Webots realtime/CPU 限制。

**Webots 窗口有菜单/场景树里有 `Go2 "go2"`，但 3D 区只有纯色天空、看不到机器人**
v0.0.9 前 `go2_webots.wbt` 的 `Viewpoint` 朝向背对原点（相机看向 -y，机器人在原点）。现在已改为
朝向原点并 `follow "go2"`，StandUp 后机器人居中显示。若你手动改过 `Viewpoint`/`follow` 或用了旧
runtime world，删掉 `/tmp/quadruped_webots_go2` 重启 launch；或把 world 的 Viewpoint 恢复成
`orientation -0.15900199 0.06586078 0.98507905 2.36676820`、`position 1.6 -1.6 1.0`、
`follow "go2"`。headless 没有 3D 视图是正常的，请用 `--webots`（默认 GUI）而不是
`--webots-headless`。窗口也可能被全屏窗口挡住，Alt+Tab 找 “Webots R2025a”。

**Webots spawner 超时 / controller_manager 一直等不到**
WSL2 上 FastDDS 发现偶发很慢（曾出现 controller_manager 30 s 后才出现、spawner default
10 s service timeout 失败）。launch 现在给 spawner `--controller-manager-timeout 120
--service-call-timeout 60 --switch-timeout 30`，`run_webots_smoke.sh` 最多等 Action 180 s。
若仍失败：看 `build/webots_smoke/webots_launch.log` / `build/ps5_joystick/stack.log`，确认没有
旧 Webots/ROS 进程（`pgrep -af 'webots|ros2_control_node|spawner'`），并可清理残留
`/dev/shm/fastrtps_*`、`/dev/shm/sem.fastrtps_*` 后重启；**不要同时跑 MuJoCo 栈**。结束用
Ctrl+C；`bash scripts/run_ps5_joystick.sh --webots` 的 cleanup 会一并清 Webots 子进程。若脚本
异常退出，用 `pkill -f 'webots_quadruped_hardware webots.launch.py'`、
`pkill -f webots_ros2_driver/driver`、`pkill -f '/usr/local/webots/bin/webots-bin'` 清理。
**时间源（v0.0.10）**：Webots 默认 `use_sim_time:=true`，launch 追加 `Ros2Supervisor` 并启动
`ros2_supervisor.py` 发 `/clock`；失败时看是否出现 `Ros2Supervisor` / `ipc://1234/Ros2Supervisor`
连上 Webots 的日志，确认 `use_sim_time:=false` 时可回退墙钟（`WEBOTS_USE_SIM_TIME=false` 也可让
smoke/PS5 wrapper 回退）。`mode:=fast` / 长时间运行时序语义仍未验证；MuJoCo 默认墙钟（无 `/clock`）。

**想切多线程 executor / CPU 对比**
`bash scripts/run_control.sh control_executor:=multi`（或 `CONTROL_EXECUTOR=multi`）；
`bash scripts/run_executor_cpu_benchmark.sh --runs 3` 与
`python3 scripts/cpu_monitor.py --duration 30`。
