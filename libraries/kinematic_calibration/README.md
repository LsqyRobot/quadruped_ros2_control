# 固定基座机械臂运动学标定

给定编码器读数和外部测量，辨识工具 TCP、关节零偏和连杆尺寸。C++17 内核支持标准 DH、Craig MDH、
展开的 URDF 空间旋量积（POE）。三种模型共用求解器，可分别或联合标定。轴数从串联链读取，支持转动、连续转动、移动和固定关节。

[算法与公式](ALGORITHM.md) · [C++ 接口](include/kinematic_calibration/solver.hpp) · [二连杆例子](examples/cpp/main.cpp) · [数据与许可](examples/SOURCES.md)

## 先试一遍

仓库根目录执行 `bash scripts/run_kinematic_calibration.sh demo`。以下命令均从本目录运行，也适用于单独拷走这个目录之后。
在 Ubuntu 22.04 上，内核需要 C++17、CMake、Eigen3、TinyXML-2。命令行另需 Python 3、pybind11、NumPy、SciPy。
常用软件包为 `build-essential cmake libeigen3-dev libtinyxml2-dev python3-dev pybind11-dev python3-numpy python3-scipy`。
可选装 `ninja-build`。日常使用无需网站、ROS、OCS2、仿真器或联网。

```bash
bash run.sh demo
bash run.sh test
bash run.sh inspect examples/fit_urdf.json
bash run.sh design examples/fit_urdf.json --count 12 --out build/selection
bash run.sh fit examples/fit_urdf.json --out build/abb
bash run.sh pivot examples/pivot.json --out build/touch
```

- `demo` 依次跑 [URDF](examples/fit_urdf.json)、[标准 DH](examples/fit_dh.json)、[Craig MDH](examples/fit_mdh.json) 和 [四点法](examples/pivot.json)。前三次用[同一份带噪位姿](examples/irb120_samples.csv)。直接双击各自的 `index.html`，可切换数据集和误差类型。
- `inspect` 打印关节顺序、空间旋量、几何零位、工具和全部参数名。参数列表是选项，里面有互相冗余的表示。
- `design` 只选测量构型，`fit` 估计参数，`pivot` 求固定触点。`--out` 必须是新目录，保留旧记录。
- 默认工作目录为当前目录下的 `build/kinematic_calibration`。仓库脚本默认使用 `$ARM_LAB_DIR/calibration`，未指定时在 `build/rsi/industrial_arms/calibration`。
  可用 `CALIBRATION_WORK_DIR` 指定工作目录，`CALIBRATION_JOBS` 指定并行编译数。显式 `--out` 相对于调用者当前目录。

## 换自己的机器人

1. 先确定固定基座、测量基准、裸末端和 TCP 的定义。将测量转换到同一基座系。若跟踪仪输出 `T_tracker_target`，先左乘已知的 `T_base_tracker`。
   裸末端是在 `tip` 指定的刚体上定义的参考系。样例选 `tool0`，它与 URDF 中名为 `flange` 的坐标系有固定旋转。
2. 复制一个配置，换 `model.file`、`base`、`tip` 或 DH 表。路径均相对 JSON 文件。用 `inspect` 核对零位和一个独立姿态，尤其注意编码器正负、关节名和长度单位。
3. 从可测构型中预留验证区。按下文的约定采样，同一时刻读取编码器和外部位姿，优先选静止构型。只用控制器自己按名义模型算出的位姿无法测出它自己的几何误差。
4. 先单项，再联合。只测 TCP 时要固定无法分辨的参数，或补测裸末端。若只有一个触点，先用 `pivot`。已有精确工具时将其放入 `model.tool`，从待估项中去掉对应参数。
5. 查看留出误差、最弱方向和单点残差。正式使用前在不同构型重新测量，并检查校正项是否与装配、零位约定相符。库不连接真实机器人或改写控制器。

### 配置样例

```json
{
  "model": {
    "type": "urdf", "file": "my_arm.urdf", "base": "base_link", "tip": "tool0",
    "tool": {"xyz": [0, 0, 0.1], "rpy": [0, 0, 0]}
  },
  "measurements": "measured.csv",
  "parameters": ["zero", "joint_3.origin_length", "tool-translation", "tool-rotvec"],
  "freeze": ["joint_6.zero"],
  "options": {"sigma_position": 0.00005, "sigma_rotation": 0.00012, "huber": 3.5}
}
```

上述 `freeze` 适用于末轴已由外部基准确定、只测 TCP 的六轴例子。若末轴本身有未知零偏，这个约束会把它吸收到工具估计中。
同一工具和法兰都能独立测量时，参考 [ABB 配置](examples/fit_urdf.json)，让末轴参与辨识。
每次只选物理意义明确的参数。组名与单项可以组合，重名、错名和未选却冻结的参数都会报错。

| 要辨识的量 | 写入 `parameters` 的值 | 含义 |
|---|---|---|
| 关节零偏 | `zero` 或 `joint_2.zero` | 全体运动轴或单轴，模型读数为 `q_sign × q_encoder + Δ` |
| 杆长 | `length` | DH/MDH 非零 a、非移动关节的非零 d，或 URDF 非零 origin 沿名义方向的增量，包含固定段 |
| DH 尺寸和扭角 | `joint_2.a`、`joint_4.d`、`joint_3.alpha` | 可点名零值尺寸。扭角绕局部 X 轴。移动关节的 d 与零偏不能同时自由 |
| URDF 尺寸 | `joint_3.origin_length` 或 `joint_3.origin_x`、`origin_y`、`origin_z` | 每项都要加关节名前缀。局部分量在父连杆系中，径向长度与完整三分量存在冗余 |
| 工具平移 | `tool-translation` 或 `tool.x`、`tool.y`、`tool.z` | 末端参考系中 TCP 的位置 |
| 工具方向 | `tool-rotation` 或 `tool.roll`、`tool.pitch`、`tool.yaw` | 沿用个人网站的 RPY 角增量，需要姿态测量 |
| 工具方向的另一种表示 | `tool-rotvec` 或 `tool.rx`、`tool.ry`、`tool.rz` | 法兰系旋转向量左乘名义朝向，适合俯仰接近 ±90°。与完整 RPY 组二选一 |

URDF 需先展开 Xacro，指定唯一从 base 到 tip 的路径。保留沿途固定变换，忽略旁支的运动。选定链上的 mimic、浮动或平面关节会被拒绝。运动学读取不解析网格、动力学或驱动配置。
标准 DH 和 Craig MDH 使用 [CSV 表头](examples/irb120_dh.csv)。用 `model.type` 显式区分 `dh`、`mdh`。
DH 允许通过 `model.base_transform` 和 `model.flange_transform` 指定首尾的固定变换，格式与工具一致。

### 测量 CSV

以两轴为例。真实机械臂每个运动关节都给一列 `q_<关节名>`，列顺序可变。

```csv
sample_id,split,frame,q_shoulder,q_slide,px,py,pz,qx,qy,qz,qw,weight
A01,train,flange,0.3,0.02,0.4,-0.1,0.5,0,0,0,1,1
A02,train,tcp,-0.2,0.1,0.35,0.2,0.4,,,,,1
B01,validation,tcp,0.4,0.05,0.25,0.3,0.6,0,0,0,1,1
```

- 表中为格式示意。默认 m、rad。配置顶层 `length_unit` 可取 `m/mm`、`angle_unit` 可取 `rad/deg`，仅对测量 CSV 生效。
  DH 表另由 `model.length_unit`、`model.angle_unit` 指定。URDF、JSON 固定变换、噪声和导出模型始终 m、rad。
- `px,py,pz` 是外部测得的目标位置。四元数固定 XYZW，表示目标系在基座系中的朝向，可整组省略或在某行全空。
  `frame` 可选，默认 `tcp`，`flange` 表示只到指定裸末端。两种 frame 可混用。可选 `weight` 为正置信权重，默认 1。
- `sample_id` 可省略，提供时要唯一。`split` 可选 `train/validation`。省略时按首次出现的关节向量分组，末尾约 20% 留出。
  两组不能有完全相同的关节向量。实际采集请主动划分轨迹、时段和构型，防止相近重复姿态造成乐观结果。注释行以 `#` 开头。
- `sigma_position`、`sigma_rotation` 为各分量的标准差，默认 0.0001 m、0.0003 rad。Huber 阈值按白化后的整条残差范数算，0 关闭降权。
  默认 `rank_tolerance=1e-7`、`max_condition=1e6`、`max_iterations=60`。这些是数值诊断设置。

### 触点法与选点

- [pivot.csv](examples/pivot.csv) 直接提供基座系的法兰位姿。若 `pivot` 配置还给了 `model`，则只给各关节列，
  内核用该模型求法兰位姿。三姿态是代数下限，实际应多次绕不同轴旋转，将同一工具尖端对到同一固定点。离群点会被降权，RMS 保留全部样本。
  姿态单一时拒绝求解。触点本身只确定平移。若另有**法兰系**中的正 X 方向一点和 XY 平面正 Y 半侧一点（m），可按 [pivot.json](examples/pivot.json) 补齐方向。
- `design` 可把配置中的 `measurements` 替换为 `candidates`。候选 CSV 只含 `q_<关节名>`，可加 `sample_id,frame,mode,weight`，
  `mode` 取 `pose` 或 `position`。复核已采数据时使用有明确 split 的原文件，只从训练行取关节值、测量类型与权重。
  输出 `selected.csv`（m、rad）和 `design.json`。这是采集优先级，不包含碰撞或路径可行性检查，不会驱动机器人。

### 判断结果与回灌

打开 `index.html` 看训练与留出误差。用 `report.json` 读秩、条件数、奇异值、零空间、标准差近似与参数值，
用 `residuals.csv` 检查原始测量。求解收敛与验证改善分开报告。留出误差未改善时需复核，不能只看 `accepted`。
欠秩、条件数过大、触及边界或未收敛时命令返回非零，保留诊断，不写补偿模型。

**二选一**。用名义模型加 `report.json` 中的 `corrections`，或者直接加载新目录中的 `model.json` 与
`calibrated.urdf` / `calibrated.csv`。`model.json` 中的工具相对原 tip 单独保存。模型副本把零偏合入了 URDF 关节原点或 DH 的 θ/d。
再次叠加零偏会补偿两次。URDF 副本中原有相对网格路径指向原资产，搬走时还需带上模型资源。
输出沿用原编码器限位，只用于运动学复核，未重辨质量、惯量、碰撞体或负载。

## 作为库使用

C++ 入口见 [examples/cpp/main.cpp](examples/cpp/main.cpp)。在独立工程中使用 `find_package(kinematic_calibration CONFIG REQUIRED)` 并链接
`kinematic_calibration::kinematic_calibration`。只编译 C++ 时不需要 Python。

```bash
cmake -S . -B build/core -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/build/install"
cmake --build build/core -j2
ctest --test-dir build/core --output-on-failure
cmake --install build/core
cmake -S examples/cpp -B build/consumer -DCMAKE_PREFIX_PATH="$PWD/build/install"
cmake --build build/consumer -j2
build/consumer/planar
```

Python 接口调用同一套 C++。先 `bash run.sh build`，再设置
`PYTHONPATH="$PWD/build/kinematic_calibration/build:$PWD/python"`，自定义工作目录时替换第一项。

```python
from pathlib import Path
from kinematic_calibration import Frame, identify
from kinematic_calibration.io import load_model, measurements, options, read_json, select

base = Path('examples')
cfg = read_json(base / 'fit_urdf.json')
arm = load_model(cfg['model'], base)
records = measurements(base / cfg['measurements'], arm, cfg)
names = select(arm, cfg['parameters'], cfg.get('freeze', []))
fit = identify(arm, [r.sample for r in records if r.split == 'train'], names, options(cfg['options']))
if not fit.accepted:
    raise RuntimeError(fit.status)
kin = arm.compile(fit.corrections)
print(kin.fk(records[-1].sample.q, Frame.TCP))
```

`experiments/` 下的工业臂仿真依赖本仓库已有实验环境。核心库、示例、命令行和随附回归均可脱离它独立使用。
