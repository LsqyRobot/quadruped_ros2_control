# UR5 与 ABB IRB 120 的 OCS2 试验

> 可以的，能从网上给我下载一下，比如ur5/abb的机器人吗，想尝试使用ocs2来控制这些机械臂

## 试验前约定

从本地 v0.0.11 的 `64d892d` 开始。工作区另有 Go2 训练和学生策略联测，不能覆盖。已有 AS2-W 控制器的关节轴、长度、代价和轮速针对自建轮臂，无法直接代替工业臂。此次用独立的固定基座仿真，先验证六轴运动与工具坐标，不绑定移动底盘或真实设备。

用 UR5 经典款和 ABB IRB 120-3/0.58 的上游描述，核对六个转动关节的顺序、轴向、角限、速度和工具坐标，比较 URDF 正运动学和 MuJoCo，位置差小于 0.1 mm，角差小于 0.01°。目标和测量均在基座坐标系，工具点为 `tool0`。

分别从同一初始姿态做 A 保持和 B 开启 OCS2 轨迹跟踪，检查带姿态变化的空间曲线。先看三对，再补足五对和独立保留条件。位置均方根误差至少降低 50%，五对中至少四对改善。每次 B 的位置均方根误差不超过 12 mm、峰值不超过 35 mm，姿态均方根误差不超过 3°、峰值不超过 8°。停稳后位置误差不超过 4 mm、角误差不超过 1°。检查实测角限、速度、伺服力矩、求解次数和异常接触。保留失败记录，仿真时钟和墙钟分别计量。

手动验证关节目标、笛卡尔目标、停止及复位，非法输入不得发出新动作。用独立仿真复核轨迹。录像取自实测关节和工具数据。保留轮臂与 Go2 的分支和接口，独立记录本轮回归。

## 实现

[操作入口和 ROS 2 接口](../../controllers/ocs2_industrial_arm_controller/README.md) · [双臂同屏视频](industrial_arms/UR5_ABB_OCS2.mp4) · [预览图](industrial_arms/overview.jpg)

按 [OCS2 Mobile Manipulator](https://leggedrobotics.github.io/ocs2/robotic_examples.html#mobile-manipulator) 中的运动学控制思路，固定基座，只把六个转角放进状态，六个关节速度作为输入。使用 [OCS2 固定版本](https://github.com/leggedrobotics/ocs2/tree/930e3f4438b9e4cb5c191e39280e7307984dbda7) 的 `GaussNewtonDDP_MPC`、iLQR 和 `MPC_MRT_Interface`。没有启动四足 OCS2 或导入原控制器的状态机。

- [模型下载](../../scripts/rsi/industrial_arms/assets.py) 从 [Universal Robots 的 UR5 描述](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/b8de82c3158ee0054d13e33bf4419806996674a1/config/ur5)和 [ROS-Industrial 的 IRB 120-3/0.58 支持包](https://github.com/ros-industrial/abb/tree/45f4769d826cf3ac62a65495f2db67b78b0c81df/abb_irb120_support)获取网格、参数和 Xacro。共 52 个文件，固定 Git 提交和逐文件 SHA-256，保留上游许可。使用局部的 ament 索引展开 Xacro，模型没有真机驱动。
- [场景转换](../../scripts/rsi/industrial_arms/scene.py) 按 `base_link` 到 `tool0` 的关节链构造 MuJoCo 模型，保留 UR5 基座的 π 旋转。按惯性坐标系转换质心和惯量，添加桌面、关节阻尼 0.06 和等效转子惯量。UR5 的 DAE 按节点变换和材质分组转为显示网格，ABB 使用原 STL。碰撞采用上游碰撞网格的凸包，忽略相邻轴承接触。
- [KDL](../../controllers/ocs2_industrial_arm_controller/src/Model.cpp) 直接读 URDF，按名称匹配电机、角限和速度限。初始角分别为 UR5 `[-12,-90,98,-98,-90,0]` 度、IRB 120 `[0,10,10,0,45,0]` 度。[规划器](../../controllers/ocs2_industrial_arm_controller/src/Mpc.cpp) 每 20 ms 取实测关节角，向前看 0.36 s，最多迭代两次。笛卡尔模式直接优化工具位置、旋转矩阵三个列向量和速度代价，关节模式改用关节角误差。优化中有角度和速度软约束，输出再按 1.35 rad/s、上游速度和剩余角度限幅。
- [指令检查](../../scripts/rsi/industrial_arms/motion.py) 用独立数据做采样逆解和接触预检，不把预解关节轨迹传入笛卡尔 MPC。接受后，[伺服](../../controllers/ocs2_industrial_arm_controller/src/Plant.cpp)按 2 ms 积分期望关节角，以质量矩阵、偏置力、位置和速度反馈算电机力矩。运行中只用电机驱动机械臂，仿真推进由 `mj_step` 完成。初始化、预检和独立显示各自有数据，显示不回写受控模型。
- [ABB 原始 Xacro](https://github.com/ros-industrial/abb/blob/45f4769d826cf3ac62a65495f2db67b78b0c81df/abb_irb120_support/urdf/irb120_3_58_macro.xacro) 各轴 `effort=0`，原 URDF 保持为 0。仿真另用 **65、65、40、12、10、7 N·m**，这些值只用于实验。UR5 来自 URDF 的上限是 150、150、150、28、28、28 N·m。
- [Webots 复核](../../scripts/rsi/industrial_arms/webots_trial.py) 读取同一套连杆参数建立 R2025a 的 ODE 世界，控制器只读 Webots 位置传感器，以差分速度、KDL 动力学和电机力矩闭环。用 Supervisor 直接量 `tool0` 姿态。这里用连杆各向同性惯量近似转子惯量，用小球作简化碰撞体，仅用于自由空间跟踪复核，不能证明任意轨迹无碰撞。

## 验收记录

2027-01-02，WSL Ubuntu 22.04，ROS 2 Humble，MuJoCo 4.2.0。首批 3 对通过后用相同代码独立复跑 5 对，顺序 AB、BA 交替。每对重新创建控制器和仿真。A 以同一伺服保持初始姿态，B 从反馈在线求解。A 用于检查目标确实发生位移，不能据此判断 OCS2 优于其他运动控制算法。

[试验定义](../../scripts/rsi/industrial_arms/trials.py) 改变起始角、方向、曲线尺寸和时长。8 字幅度按臂长调整，工具姿态绕三轴变化。以每次物理步进后的同一时刻目标和测量相减，位置取三维欧氏距离，姿态取相对旋转角。均方根只统计运动段，峰值包含后续 0.8 s 保持段，终值取保持段末尾。

| 五对试验 | UR5 | ABB IRB 120 |
|---|---:|---:|
| 位置均方根误差至少降低 50% | 5/5 | 5/5 |
| 首对 A → B 位置均方根误差（mm） | 145.412 → 0.0137 | 111.967 → 0.0381 |
| B 最差位置均方根 / 全程峰值（mm） | 0.0164 / 0.0315 | 0.0563 / 0.1967 |
| B 最差姿态均方根 / 全程峰值（°） | 0.0122 / 0.0198 | 0.0370 / 0.1336 |
| B 停稳位置 / 角度误差 | < 0.001 mm / < 0.001° | < 0.001 mm / < 0.001° |
| B 实测速度峰值占 URDF 上限 | 19.1% | 10.7% |
| B 实测力矩峰值占仿真上限 | 14.8% | 18.7% |
| B 求解次数 / 单次超过 20 ms | 2800 / 0 | 2800 / 0 |

最后这轮无异常接触、越界或力矩截断。两侧最慢求解各为 17.90 ms 和 1.49 ms。该次墙钟统计不构成实时调度保证。A 和 B 的合计数据、输入与观测都写入时间戳目录。画面上的绿色轨迹来自实测，虚线来自目标。

| 独立复核 | UR5（位置 RMS / 峰值） | IRB 120（位置 RMS / 峰值） |
|---|---:|---:|
| MuJoCo 保留起点，反向 8 字中途对第二轴施加 3 N·m 共 80 ms | 0.0218 / 0.1370 mm | 0.0466 / 0.2710 mm |
| Webots，从标称起点重新求解 640 次 | 0.0136 / 0.0301 mm | 0.0382 / 0.0966 mm |

两款臂分别验证了 128 个固定种子的随机姿态，KDL 与 MuJoCo 的工具位姿差均满足 0.1 mm / 0.01° 判据，解析雅可比也通过差分比对。Webots 与 KDL 的最大位置差低于 0.001 mm，角差低于 0.0002°。这些是同一标称几何下的数值检查。未知负载、真实关节摩擦、传感器噪声、基座挠曲、抓手、移动底盘和门把手接触均未纳入验收。

### 排查与回归

- 首版 ABB 画圆在第 273 个采样点触发预计速度过大。保留限速，把该机型标称圆半径从约 94.7 mm 调到 80.85 mm，默认画圆重新通过。指令预检离散采样，无法替代全路径碰撞规划。
- 首次环境把个人 NumPy 2 和系统 SciPy 混用。专用启动脚本切回系统包。全新目录重新下载、编译并复跑两款机械臂后，两份模型 ZIP 分别与原包逐字节一致。
- 本机初次 ROS 测试和原 Go2 的一次 MuJoCo 启动都遇到发现超时。用两个简单消息进程复现，在本实验进程内使用仅共享内存的 Fast DDS 配置后复测通过。两台臂均实测了拒绝错误坐标系、工具目标、乱序具名关节目标、回位和运动中停止。另用 `ros2 topic pub` 和 `echo` 验证文档里的 ROS 入口。
- 实际 WSLg 窗口测试了 48 个正反向点动、两款机型切换、画圆、空间 8 字、空格停止、回位和重置。第一次视频编码中断后改为分段渲染，完整视频 1920×1080、25 fps，321 帧全量解码通过。
- Go2 静态 20 项和 C++ 45 项通过，MuJoCo 探针重试完成起立并切入 locomotion，Webots 起立、前进 8 s 和停止通过，机身前向位移 1.631 m。为保护并行实验，两个原探针运行时只清理自己的进程组。AS2-W 原轮臂 11 个 gtest 通过。保留原四足 OCS2，未启动或验收该控制器。

### 复跑

```bash
bash scripts/build_industrial_arm.sh
bash scripts/run_industrial_arm.sh --robot both --suite
bash scripts/run_industrial_arm.sh --robot both --webots
(
  source scripts/industrial_arm_env.sh
  python3 scripts/rsi/industrial_arms/check.py
  python3 scripts/rsi/industrial_arms/check_gui.py
  ROS_DOMAIN_ID=78 python3 scripts/rsi/industrial_arms/check_ros.py
)
```

`--suite` 生成 `pairs.json` 和每个场景的时序、参数与结果。`--webots` 另存世界文件、进程日志、传感器记录和指标。录像命令与操作方法见[控制器指南](../../controllers/ocs2_industrial_arm_controller/README.md)。
