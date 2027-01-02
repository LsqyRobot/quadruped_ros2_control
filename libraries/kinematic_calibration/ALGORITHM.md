# 算法笔记

建议先读 [二连杆调用示例](examples/cpp/main.cpp)，再沿下面的顺序看实现。
所有长度在内核中用 m，转角用 rad。$T_{AB}$ 将 B 系中的点变换到 A 系，使用列向量。

## 1. 正运动学和物理参数

[模型接口](include/kinematic_calibration/model.hpp) 将一次任务分成名义模型 `Model`、按名称给出的增量 `Corrections` 和编译后的 `Kinematics`。
[模型实现](src/model.cpp) 的 `Model::compile` 只需在更新参数后调用一次。该轮全部样本共享同一个几何模型。
`fk` 默认返回基座 B 到工具 T 的变换。`Frame::Flange` 返回基座到配置中裸末端 F 的变换。

$$
u_i=s_i q_{i,\mathrm{encoder}} + \delta_i,\qquad
T_{BT}(q)=T_{BF}(q;\ell,\delta)\,T_{FT}.
$$

$s_i$ 是 DH 表的 `q_sign`，URDF 为 1，URDF 轴的正负已经在轴向量中。
转动关节在 $\theta_i$ 上加 $u_i$，移动关节在 $d_i$ 上加 $u_i$。固定关节不消耗编码器列。

### 标准 DH 和 Craig MDH

取 $Z_i=R_z(\theta_i)T_z(d_i)$，$X_i=T_x(a_i)R_x(\alpha_i)$。
标准 DH 每行为 $Z_i X_i$。Craig MDH 每行为 $X_{i-1} Z_i$，这一行的 `a,alpha` 对应上一段。
`Kinematics::evaluate` 直接相乘，允许首尾固定变换。两套表的数值不能只改标签。
例子中标准表末段 $X_n=I$，可将各行 X 移到下一行，首行补单位变换。一般情形还要把末段 X 并入法兰固定变换。

### URDF 空间旋量积

[URDF 读取](src/urdf.cpp) 先校验树和基座、末端关系，再从指定 tip 回溯到 base。
在几何零位，从基座累乘所有 `origin`。对关节 i，取其零位原点 $p_i$ 和归一化后转到基座系的轴 $a_i$。

$$
S_i=\begin{cases}
[a_i\ ;\ p_i\times a_i] & \text{revolute}\\
[0\ ;\ a_i] & \text{prismatic}
\end{cases}
\qquad
T_{BF}=\exp([S_1]u_1)\cdots\exp([S_n]u_n)\,M .
$$

$S=[\omega;v]$。`Screw::exp` 处理单位转轴、零螺距和纯平移。转轴的平移项为
$(I-R)(\omega\times v)$，移动关节为 $u v$。$M$ 是所有几何固定段累乘的结果，包含末端适配器，不含零偏。
`Kinematics::screws()` 与 `home()` 可直接检查 $S_i$ 和 $M$。
该约定可对照 [Modern Robotics 第 4.1.1 节](https://modernrobotics.northwestern.edu/nu-gm-book-resource/4-1-1-product-of-exponentials-formula-in-the-space-frame/) 和[其开源实现](https://github.com/NxRLab/ModernRobotics)。

`origin_length` 把原始非零杆向量 $b$ 改为 $b+\Delta l\,b/\|b\|$。
`origin_x/y/z` 沿父系坐标轴修正。更新后重算全部受影响的 $S_i$ 和 $M$，避免只修正末端平移造成的错误。
轴方向仍来自 URDF，当前不自由拟合轴倾斜和轴线所有 Plücker 分量，也不从网格反推尺寸。

### 工具表示

工具平移是 $p_{FT}$ 的加性增量。朝向有两个可选的参数组。

- `tool-rotation` 沿用网站定义，分别修正 roll、pitch、yaw，再按 $R_z R_y R_x$ 组合。
- `tool-rotvec` 取 $R_{FT}=\exp([\phi]_\times)R_{FT,0}$，$\phi$ 在 F 系表达。绕 TCP 自身旋转，位置不变。
  `rotationIncrement` 同时返回 SO(3) 左雅可比 $J_l(\phi)$。俯仰 ±90° 时 RPY 表示损失一维，局部旋转向量仍可更新全部三维。

## 2. 解析参数雅可比

`Model::compile` 为每个参数记录一个几何零位旋量和前方运动关节个数 k。
零偏使用该关节本身的旋量，杆长使用平移旋量，扭角使用绕相应 X 轴的转动旋量。
例如标准 DH 的 $a_i$ 在本轴运动之后，Craig MDH 当前行的 $a_{i-1}$ 在本轴运动之前。因此其前缀相差一个运动关节。

在 `Kinematics::linearize` 中，$G_k=(R_g,t_g)$ 是前 k 轴造成的位移变换。POE 路径直接取指数积前缀，
DH 路径取当前前缀乘几何零位前缀的逆。对预测点 $p$，参数 j 的一列为

$$
\omega'_j=R_g\omega_j,\qquad
J_{p,j}=R_g v_j+\omega'_j\times(p-t_g),\qquad
J_{\omega,j}=\omega'_j.
$$

以上等价于空间伴随变换再求点速度。裸末端观测中所有工具列为零。TCP 观测中的工具旋转对位置导数精确为零。
[内核测试](tests/core.cpp) 用正负 $2\times10^{-6}$ 的中心差分检查两种 frame，包括非零增量和反向编码器。
`jacobian` 返回几何导数，尚未乘噪声权重。要算编码器导数可取各 `.zero` 列后分别乘 $s_i$。

## 3. 拟合、抗粗差与可观测性

[求解器](src/solver.cpp) 的 `Problem::evaluate` 对每个样本生成白化残差。没有姿态时只保留前三行。

$$
r_i =
\begin{bmatrix}
(p_i-\hat p_i)/\sigma_p\\
\operatorname{Log}(R_i\hat R_i^\top)^\vee/\sigma_R
\end{bmatrix},
\qquad
\min_\Delta \sum_i w_i\,\rho_\kappa(\|r_i\|_2).
$$

帽号为外部测量。使用空间旋转误差，与几何雅可比同系，避免直接相减欧拉角。对 $\varphi=\operatorname{Log}(R_i\hat R_i^\top)^\vee$，
旋转残差导数为 $J_l^{-1}(\varphi)J_\omega/\sigma_R$。`leftJacobianInverse` 对小角度使用级数。
Huber 的二次区间为 $\|r_i\|\le\kappa$，超过阈值后整条样本乘同一个权重。试步使用原始 Huber 损失比较，降权不会删掉报告中的粗差。

设物理增量 $\Delta=D x$，D 的对角项为每个参数的 `scale`。`identify` 对按权重、噪声、尺度处理后的测量雅可比作 SVD，得到 $U\Sigma V^\top$。
Levenberg–Marquardt 的试步为

$$
\Delta x=-V\operatorname{diag}\left(\frac{\sigma_j}{\sigma_j^2+\lambda}\right)U^\top r .
$$

其中 r 包含本轮的置信权重与鲁棒权重。试步投影到各参数边界，下降则减小阻尼，否则增大阻尼重试。
这是名义值附近的局部估计。`inspect` 可查增量界限，标定量过大、触边、无进展或超过迭代数时不发放修正量。

当所有试步都无法再降低代价时，额外检查数值精度。令 ε 为双精度机器精度，m 为残差行数。
若**无阻尼**的尺度化步长无穷范数不超过 √ε × (1 + ‖x‖∞)，且线性子问题预计收益
½‖Uᵀr‖² 不超过 ε × m × 当前代价，则记录 `converged_roundoff`。否则记录 `no_progress` 并拒绝输出。
这两项诊断在报告中分别为 `step_infinity` 和 `predicted_decrease`。秩与触边检查不变。
[数值压力测试](tests/stress.py) 复现带粗差的小步情形，几何正确性另由独立仿真检查。

### 哪些量不能一起估

数值秩使用加阻尼前的测量雅可比，阈值为最大奇异值乘相对容差与浮点噪声下限的较大者。
`nullspace_scaled` 给出全部丢失方向，`weakest_scaled` 给出最弱的右奇异向量。
要换回物理量方向需乘 D。条件数同样基于缩放后的雅可比。
局部标准差由 $D V\Sigma^{-2} V^\top D$ 的对角项乘残差方差后开方。
使用 Huber 时这只是末次加权近似。欠秩或自由度不足时不提供标准差。

| 现象 | 原因 | 如何重新采集或选参 |
|---|---|---|
| 只有 TCP 点位置，工具 RPY 无解 | 工具自身旋转不影响这个点的位置 | 测姿态，或用工具上的方向基准 |
| 只有 TCP 位姿，末轴零偏与完整工具同时自由 | 末轴转动可被一个固定的工具安装变换吸收 | 增加裸末端测量，或固定已知的末轴零偏 |
| 末段杆长与工具平移耦合 | 两者给出同一常量位移 | 独立量末段长度或补测裸末端 |
| 若干 d 项无法分开 | 相邻平行轴的某些沿轴位移只有总量可辨 | 保留独立组合，测中间标记或固定一个尺寸 |
| 训练残差很低，留出误差很高 | 激励不足、坐标变换误差、柔顺或温漂等 | 换构型和时段重复采样，检查假设 |

例如 ABB 样例只保留工具观测后，17 列只有 15 个独立方向。再多采相同类型的末端姿态仍不能区分这些量。
加入法兰测量后，本例为 17/17。满秩是局部条件，无法排除模型外系统误差。

## 4. 工具触点与测量选择

`calibratePivot` 在已知每次法兰位姿 $(R_i,p_i)$ 的条件下，堆叠 $[R_i,-I][t;c]=-p_i$。
SVD 求工具尖端 t 和基座中的公共触点 c，再用 Huber 迭代重加权。只绕一个轴改变姿态时沿轴分量不可辨。
`toolFromPoints` 用正 X 参考点构造 $\hat x$，再取 $\hat z=\operatorname{normalize}(\hat x\times(p_{xy}-t))$，
$\hat y=\hat z\times\hat x$，拒绝近共线基准。

[选点](python/kinematic_calibration/design.py) 在名义模型处预计算白化的各个测量块，
贪心选择使 $\log\det(F+J_i^\top J_i)$ 增加最多的候选，其中 $F$ 累加已选块的信息矩阵。
为前几次排序加的微小对角项不会计入最终秩。结果只反映候选集合和名义线性化的质量。
相关背景见[机器人标定测量姿态选择](https://journals.sagepub.com/doi/10.1177/0278364905053185)。

## 5. 从哪里核对

- [数据导入和补偿导出](python/kinematic_calibration/io.py) · [留出验证](python/kinematic_calibration/fit.py) · [接口回归](tests/test_interface.py)
- [个人网站交叉测试](experiments/workbench.py) 直接调用原网站的 CLI。本站参数名中已有的零偏、DH 尺寸、URDF 径向尺寸与工具 RPY 保持原含义。
- [ROS-Industrial 运动学标定](https://ros-industrial.github.io/industrial_calibration/group__optimizations__kinematic__calibration.html) 可作其他测量模型的参考。这里的观测是已转换到基座坐标系的外部点位或位姿。
- [工业臂试验](experiments/industrial.py) 在独立的 URDF 副本上加机械误差，再从 KDL 和 MuJoCo 取读数。补偿后另做新构型、逆解和动态控制器回放。
