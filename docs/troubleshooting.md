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
`|rx| ≲ 0.4` 时 guide 可能不转向；长时大输入 TROTTING 已知偶发失稳；键盘速度锁存，空格清零；
详见 [../todo.md](../todo.md) 与 [../tests/README.md](../tests/README.md)。

**想切多线程 executor / CPU 对比**
`bash scripts/run_control.sh control_executor:=multi`（或 `CONTROL_EXECUTOR=multi`）；
`bash scripts/run_executor_cpu_benchmark.sh --runs 3` 与
`python3 scripts/cpu_monitor.py --duration 30`。
