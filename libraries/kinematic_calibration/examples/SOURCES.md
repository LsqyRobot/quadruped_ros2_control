# 样例来源与改动

## ABB IRB 120-3/0.58

- [ROS-Industrial abb_irb120_support 原始描述](https://github.com/ros-industrial/abb/blob/45f4769d826cf3ac62a65495f2db67b78b0c81df/abb_irb120_support/urdf/irb120_3_58_macro.xacro)，[随附 Apache-2.0 许可](LICENSE-abb_irb120_support.txt)。
- [irb120.urdf](irb120.urdf) 取自本工程的已展开模型。只保留 `base_link` 到 `tool0` 的运动学链，
  去掉网格、惯量、世界和旁支，改机器人名。关节限位里的 `effort=0` 保留原始值。此文件不能作为实机或动力学配置。
- [标准 DH](irb120_dh.csv) 与 [Craig MDH](irb120_mdh.csv) 是按该链建立的等效运动学表。
  第 2 轴静态角为 −π/2，第 6 轴为 π，末端与 `tool0` 对齐。这里的 DH 表不代表厂家的内部控制参数。
- [irb120_samples.csv](irb120_samples.csv) 是本项目生成的算法测试数据。用 `experiments/industrial.py screen`
  的 `irb120/701/samples.csv` 复现。120 条训练数据中有 40 条法兰、80 条工具测量，含 6 条粗差。
  剩余 40 条是未参与拟合的工具位姿，所有位姿都带噪。求解器只读关节值和测量，样例不嵌入答案。

## UR5 经典版

- [Universal Robots 的 UR5 名义几何](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/b8de82c3158ee0054d13e33bf4419806996674a1/config/ur5/default_kinematics.yaml)，[随附许可](LICENSE-ur_description.txt)。
- [标准 DH](ur5_dh.csv) 与 [Craig MDH](ur5_mdh.csv) 采用该几何和转轴定义。第一轴的静态 π 角包含
  `base_link` 到内部基座的反向。上臂、前臂的有向长度是负数，不能直接改成正值。保留上游对第三轴的限位。
- 仿真实验使用展开后的完整 URDF，取 `base_link` 到 `tool0`。真实机器人仍需核实型号、安装基准和实际控制器中的校准补偿。

## 其他

[pivot.csv](pivot.csv) 为 4 个手工设定法兰旋转生成的无噪声公共触点示例。
[平面二连杆](cpp/main.cpp) 直接用两段平面三角函数生成位置，演示其他工程怎样调用库。
