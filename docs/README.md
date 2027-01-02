# 文档索引

> 根 [README.md](../README.md) 只放导航、演示和最短路径；详细内容按下面分类维护。
> 新增文档时请在这里加一行，并从对应的一级 README/相关 README 链入。

## 开始使用

| 文档 | 内容 |
|---|---|
| [Quick Start](quickstart.md) | 首次安装/构建、启动 RL 控制栈、rqt/StandUp Action、guide 键盘、随机摔倒演示 |
| [构建、测试与验证](build_test.md) | build/test/probe/smoke/Conan 命令、当前验证摘要、维护约定 |
| [常见问题](troubleshooting.md) | ROS 环境、Conan/构建、DDS/spawner、rqt/Action、WSLg 截图、随机演示、guide 限制 |

## 架构与模块

| 文档 | 内容 |
|---|---|
| [系统架构、环境与能力边界](architecture.md) | 当前环境版本、两套 DDS 数据流、策略槽位、能力边界、模块地图 |
| [多本体控制：动态 DOF 与状态机 profile（设计稿）](embodiment_profile.md) | 动态关节数已完成；状态机 profile/配置化的边界、草案与落地顺序（未实现部分明确标注） |
| [硬件层说明（hardwares）](../hardwares/README.md) | **`ros2_control` 如何加载/使用 hardware 模块；接口契约；非 ROS 话题下 MuJoCo 与真机如何兼容** |
| [hardware_unitree_sdk2](../hardwares/hardware_unitree_sdk2/README.md) | Go2 硬件插件实现：DDS 通道、接口映射、xacro 参数、构建、限制 |
| [Webots 仿真接入（v0.0.9）](webots.md) · [包实现](../hardwares/webots_quadruped_hardware/README.md) | Webots R2025a：base 物理修复、GUI/headless 一键启动、odometer、StandUp+vx 行走+PS5 验证与限制 |
| [控制器索引（controllers）](../controllers/README.md) | RL / guide / OCS2 / leg PD 控制器定位、接口与启动差异、扩展方法 |
| [AS2-W 轮臂控制器](../controllers/ocs2_wheel_arm_controller/README.md) · [开门实验](rsi/wheel_arm.md) | 独立 OCS2、手动联动、OpenDoor 动作、被动门闩与 MuJoCo / Webots 对照 |
| [UR5 和 ABB IRB 120](../controllers/ocs2_industrial_arm_controller/README.md) · [工业臂试验](rsi/industrial_arms.md) | 获取模型、OCS2 末端与关节控制、MuJoCo 窗口、ROS 2 本机接口和 Webots 复核 |
| [运动学标定](../libraries/kinematic_calibration/README.md) · [算法](../libraries/kinematic_calibration/ALGORITHM.md) · [配对试验](rsi/kinematic_calibration.md) | 独立 C++ 库、Python 接口、工具触点法、DH/MDH/URDF 旋量模型、参数可观测性与控制回放 |
| [RL 控制器状态机](state_machine/README.md) | 3 状态 FSM、StandUp Action、command 表、门限、时序、已知问题、Excalidraw 图 |
| [命令输入与 rqt](../commands/README.md) | `/control_input`、StandUp Action、rqt 页、键盘/手柄节点、PS5 手柄 |
| [手柄控制（joystick）](joystick/README.md) · [PS5 DualSense 手柄控制 Go2](joystick/ps5_joystick_contol.md) | Windows HID 桥 → WSL UDP ROS2 node：L2+X 状态相关站立/趴下、摇杆 vx/vy/rz、启动/排错/验证 |
| [quadruped_bringup](../libraries/quadruped_bringup/README.md) | 共享 `mujoco.launch.py` 与启动参数 |
| [rl_inference](../libraries/rl_inference/README.md) | TorchScript/ONNX/MNN 后端、观测历史 |
| [go2_description](../descriptions/unitree/go2_description/README.md) / [as2w_description](../descriptions/unitree/as2w_description/README.md) | 机型 xacro/模型/控制参数；AS2-W 待办 |
| [walk_natural（Go2 主运动模型）](../descriptions/unitree/go2_description/config/onnx/walk_natural/README.md) | v0.0.8 自训 Go2 行走策略：225 维观测契约、per-leg 关节顺序、实测与限制 |
| [g1_description](../descriptions/unitree/g1_description/README.md) | **G1 29-DoF 人形（v0.0.8 passive-only）**：xacro/URDF+网格、`HardwareUnitreeG1`、PASSIVE 启动、eth4 接口说明、限制 |

## 验证、测试与参考

| 文档 | 内容 |
|---|---|
| [当前验证记录（v0.0.10）](validation/v0.0.10/README.md) | Webots R2025a + walk_natural v13 + PS5 控制 MP4/GIF、8 s smoke、实测与限制 |
| [v0.0.9 验证记录](validation/v0.0.9/README.md) | 上一版 Webots + PS5 控制视频（v11 权重，已替换） |
| [v0.0.6 基线验证](validation/v0.0.6/README.md) | Action/rqt/自动恢复/随机摔倒演示、测试计数、完整实测与限制 |
| [验证索引](validation/README.md) | 当前版本验证记录入口 |
| [tests/README.md](../tests/README.md) | pytest 32 项、gtest 38 cases、断言清单、测试产物与限制 |
| [conan/README.md](../conan/README.md) | Conan 2 recipes/consumer/lock/toolchain 与集成说明 |
| [tests/test_static_config.py](../tests/test_static_config.py) | 接口/plugin/xacro/模型/FSM 的静态契约测试源码 |
| [todo.md](../todo.md) | 当前未解决问题 / 未验收项（RL、rqt、AS2-W、guide、测试/Conan） |
| [version.txt](../version.txt) | 当前版本（v0.0.6）变更与验证摘要 |
| [AGENTS.md](../AGENTS.md) | 智能体接手说明：当前状态、协作约定、构建/验证命令、代码地图 |

## 文档维护约定

1. **README 只做导航 + 演示 + 最短路径**；内容变长就移到对应分类文档并在这里登记。
2. **硬件相关**写到 [hardwares/README.md](../hardwares/README.md)（机制/接口合同/通信兼容）
   与 [hardware_unitree_sdk2/README.md](../hardwares/hardware_unitree_sdk2/README.md)
   （包细节）；新增 hardware 插件时同步两者及 `tests/test_static_config.py`。Webots 适配写
  [webots_quadruped_hardware/README.md](../hardwares/webots_quadruped_hardware/README.md)
  与 [quickstart.md](quickstart.md) 的 Webots 小节。
3. **状态机/接口/门限变化**同步 [state_machine/README.md](state_machine/README.md)、
   图、rqt README、`tests/README.md` 与当前 validation。
4. **只保留当前版本**验证/媒体；新版本发布时删上一版验证目录与媒体（git 历史可找回）。
5. 改完检查相对链接（本仓库用临时 `check_all_md_links.py` 或手工/CI）与 `git diff --check`。
