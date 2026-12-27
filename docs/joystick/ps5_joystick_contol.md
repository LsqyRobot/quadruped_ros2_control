# PS5 DualSense 手柄控制 Go2（Windows → WSL）

> 2026-12-28 新增。检测到主机插着 **Sony DualSense Wireless Controller**（USB
> `VID_054C & PID_0CE6`，Windows 里是 `HID-compliant game controller`），但 WSL2 里看不到
> `/dev/input`（未装 usbipd）。所以用 **Windows 侧 HID 桥 + WSL 侧 ROS2 节点** 接入：
> 不依赖 usbipd，也不装第三方 Python 包。手柄控制目标为当前的 RL 控制器
> (`rl=walk_natural` + `stand=stand_up`，`ROS_DOMAIN_ID` 默认 0)。
> **L2+X 是站立/趴下共用键，按当前状态走**：PASSIVE 或 FIXEDDOWN 按 → StandUp 站立；
> RL（站立/行走/stand_up）按 → FIXEDDOWN 趴下。

## 一键启动（推荐）：`run_ps5_joystick.sh`

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
bash scripts/run_ps5_joystick.sh
```

默认这一条命令会完成：

1. 检测是否已有 Go2 RL 栈（`rl_quadruped_controller ... mujoco.launch.py` / StandUp Action）；
   没有就自动启动 **MuJoCo + walk_natural + stand_up**（默认 headless），并等 StandUp Action ready；
2. 通过 WSL interop 直接调用 Windows `python.exe`（PowerShell 查路径），自动启动
   `scripts/ps5_bridge_windows.py`（DualSense HID → UDP 39876，自动取 WSL IP）；
3. 前台运行 WSL PS5 node（日志实时显示，并写 `build/ps5_joystick/node.log`）。
   按 **Ctrl+C** 会同时停 node、Windows bridge 以及脚本自己启动的 RL 栈（已运行的旧栈不会动）。

常用选项：

| 选项 | 作用 |
|---|---|
| `--no-stack` | 不检测/启动 RL 栈（假设你已经自己起好了 Go2 RL 栈） |
| `--no-bridge` | 不自动起 Windows bridge（手动运行 `scripts\run_ps5_bridge_windows.cmd`） |
| `--rviz` | 自动启动 RL 栈时带 RViz（默认 `use_rviz:=false` 无界面） |
| `--port N` | UDP 端口（默认 39876，同时给 node 和 bridge） |
| `--vx-max/--vy-max/--rz-max/--deadzone/--timeout/--rate` | 转发给 WSL node，调速度和摇杆参数 |

日志目录：`build/ps5_joystick/{stack,node,bridge}.log`；脚本启动时会打印路径。
如果自动启动 Windows bridge 失败（例如 WSL interop 找不到 PowerShell），在 Windows 手动运行
`scripts\run_ps5_bridge_windows.cmd` 即可（加 `--no-bridge` 避免重复尝试）。已有 RL 栈时可加
`--no-stack`，此时 Ctrl+C 不会停掉你自己的栈。

## 操作映射（L2+X 状态相关：站立 / 趴下）

| 输入 | 动作 |
|---|---|
| **L2 + Cross (X)** | **站立/趴下共用键，按 `fsm_state` 状态走**：<br>• `passive` 或 `fixed down` → 调用 **StandUp Action** `/rl_quadruped_controller/stand_up`（趴着/阻尼时站立；走完整 `PASSIVE/FIXEDDOWN → RL stand_up → RL locomotion`，与 rqt 绿色按钮同一 Action）<br>• `rl`（`stand_up` 或 `locomotion`，即站立/行走中）→ 发 `command=2` → **FIXEDDOWN 趴下**（并取消 active StandUp goal、twist 清零）<br>• 状态还没收到（未知）→ 忽略并打 warning（等 `/rl_quadruped_controller/fsm_state` 到达再按） |
| **L2 + Circle (O)** | 发 `command=1` → **PASSIVE** 阻尼（并取消正在进行的 StandUp goal），twist 清零 |
| **L2 + Square** | 发 `command=2` → **FIXEDDOWN**（并取消正在进行的 StandUp goal），twist 清零 |
| **L2 + Triangle** | 取消正在进行的 StandUp goal（无 goal 时只清零 twist；不切 command） |
| 左摇杆 上/下 | `vx` 前进/后退；默认最大 ±0.60 m/s |
| 左摇杆 左/右 | `vy` 左/右（左 = +vy）；默认最大 ±0.40 m/s |
| 右摇杆 左/右 | `rz` 旋转（左 = 逆时针 +，右 = 顺时针 -）；默认最大 ±0.60 rad/s |
| 松开摇杆 / 桥超过 0.35 s 无数据 | twist 清零（deadman）；command 保持当前值 |
| 其余按键、右摇杆上下、R2、触摸板、陀螺仪 | 暂未映射 |

- **边沿触发**：L2+X 只在“L2+Cross 从没按到按下”的瞬间执行一次；按住不会反复发。
  已有 pending/active StandUp goal 时再按 L2+X（此时仍处 `passive/fixed down`）会忽略（打日志）。
- **状态订阅**：node 用 transient_local QoS 订阅 `/rl_quadruped_controller/fsm_state`
  （`passive`/`fixed down`/`rl`）和 `/rl_quadruped_controller/rl_phase`（`stand_up`/`locomotion`），
  日志会打印 `fsm_state:`/`rl_phase:` 变化。L2+X 站立/趴下就是按这两个状态判断的：
  - `passive` / `fixed down` → StandUp；`rl` → FIXEDDOWN（command=2）；
  - 注意 **FIXEDDOWN 也算“趴下状态”**：从 RL 用 L2+X 趴下后停在 `fixed down`，再按 L2+X 会
    重新起立（不必先切 PASSIVE）。
  - 如果第一次按 L2+X 时 node 还没收到 `fsm_state`，日志会有
    `L2+X ignored: fsm_state=... not available yet`；等状态到达后再按即可。
- 摇杆有**每轴 0.25 deadzone 并重映射到完整范围**（本机静止时右摇杆原始值有约 `-0.20`
  偏移，0.25 deadzone 正好抑制；见下文“静止漂移”）。
- node 持续 50 Hz 发布统一 `/control_input`（`Header(stamp)+command+body Twist`）：
  `vx`→`twist.linear.x`、`vy`→`twist.linear.y`、`rz`→`twist.angular.z`，`frame_id="base"`；
  action 成功后自动 `RL locomotion` 时摇杆立即生效。
- 速度参数可调：`bash scripts/run_ps5_control.sh --vx-max 0.6 --vy-max 0.4 --rz-max 0.6
  --deadzone 0.25 --timeout 0.35 --port 39876`。

## 手动分步启动（3 个终端，可选，便于排错）

### 1. WSL：先起 Go2 RL 控制栈

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
ROS_DOMAIN_ID=0 ros2 launch rl_quadruped_controller mujoco.launch.py   pkg_description:=go2_description use_rviz:=false
```

（也可用你平时的手动启动方式；`rl=walk_natural`、`stand=stand_up` 默认生效。）

### 2. WSL：启动 PS5 ROS2 节点

```bash
cd ~/quadruped_ros2_control
source scripts/env.sh
bash scripts/run_ps5_control.sh
```

它会监听 UDP `0.0.0.0:39876`，并打印 mapping。`ROS_DOMAIN_ID` 要与 controller 相同
（默认 0；从同一终端 `source env.sh` 即可）。

### 3. Windows：启动 HID 桥

从 Windows PowerShell / cmd：

```powershell
cd \\wsl.localhost\Ubuntu-22.04\home\lsqy_robot\quadruped_ros2_control\scripts
.\run_ps5_bridge_windows.cmd
# 或：
python \\wsl.localhost\Ubuntu-22.04\home\lsqy_robot\quadruped_ros2_control\scripts\ps5_bridge_windows.py
```

- 需要 Windows 的 Python 3（本机 `python` = Python 3.11.9，只用标准库）。
- 桥会自动用 `wsl.exe -d Ubuntu-22.04 hostname -I` 找到 WSL IP（本机 `192.168.31.14`），
  UDP 发到 `39876`；如果网卡/IP 变了，手动加 `--host <wsl-ip>`（或 `$env:PS5_WSL_HOST`）。
- 启动后打印 `Connected: DualSense Wireless Controller | ...`；按键变化时打印
  `[PS5] buttons=...`（例如按住 L2 再按 X 会看到 `L2,Cross(X)`）。
- 初始在 PASSIVE，按 **L2 + X**：node 日志应出现 `L2+X -> StandUp Action goal` →
  `StandUp goal accepted` → feedback → `StandUp finished: success=True`，机器人起立并进入
  RL locomotion；随后推左摇杆即可前进。**再次按 L2+X**（此时 RL locomotion）：
  `L2+X in RL / locomotion -> FIXEDDOWN (command=2, down)` → 机器人趴下；停在
  `fixed down` 后**再按 L2+X** → 重新 StandUp 起立。
- 调试：`--seconds 5` 跑 5 秒后退出；`--quiet-buttons` 关闭按键变化日志；`--port` / `--hz`
  可改。WSL node 侧用 `--debug` 没有该参数（日志已包含连接/动作/超时）。

## 背景：为什么是 Windows 侧桥

- Windows 已检测到：`DualSense Wireless Controller`（USB `VID_054C&PID_0CE6`），
  `HID-compliant game controller`（`HID\VID_054C&PID_0CE6&MI_03\...`），另有音频端点；
  `joyGetPosEx` 也识别为 6 轴 15 按钮设备。
- WSL2 的 `/dev/input` 为空，没有 `usbipd` 服务，所以 Linux 的 `joy` 节点/`evdev` 拿不到它；
  同时 WSL 里没有安装 `pygame/hid/inputs` 等库。
- 因此：
  1. `scripts/ps5_bridge_windows.py`（Windows Python，纯 `ctypes`）直接读 DualSense 的
     **HID report 0x01**（64 B），解析摇杆/扳机/按键后通过 **UDP** 发送 JSON；
  2. `scripts/tools/ps5_control_node.py`（WSL rclpy）接收 UDP，做 deadzone/轴映射、按键边沿
     判断，发布统一 `/control_input` 并调用 StandUp Action；
  3. `scripts/run_ps5_control.sh` 是 WSL 启动器，`scripts/run_ps5_bridge_windows.cmd` 是
     Windows 双击/命令行启动器。

DualSense USB 报告字段（桥已按此解析，来源：DualSense HID 报告布局 / Linux
`hid-playstation`）：`[1..4]` 左/右摇杆 XY，`[5][6]` L2/R2 模拟量，`[8]` 低半字节 dpad +
高半字节 `0x10 Square / 0x20 Cross / 0x40 Circle / 0x80 Triangle`，`[9]` L1/R1/L2/R2/
Create/Options/L3/R3，`[10]` PS/Touchpad/Mute。

## 已做的验证（2026-12-28，MuJoCo）

1. **Windows 设备检测**：PowerShell `Get-PnpDevice` / `Win32_PnPEntity` 找到 DualSense USB
   VID_054C PID_0CE6；HID 枚举并用 `CreateFile` 打开 `MI_03` gamepad 接口成功（usage page 1 /
   usage 5，输入报告 64 B）；读到 idle 报告（e.g. `01 7f 80 66 8a 00 00 8e 08 ...`）。
2. **Windows→WSL UDP**：桥自动检测 WSL IP，实发 UDP 到 WSL 的 39876 端口；WSL node 日志
   `PS5 bridge connected (UDP state received)` / `PS5 control active`，持续收包无报错。
   单独 idle 5 s 测试：右摇杆 drift（lx=-0.01, ly=0, rx=-0.20, ry=-0.08）被 0.25 deadzone
   抑制，无动作。
3. **节点+控制栈端到端（UDP 合成按键）**：起 MuJoCo RL 栈 + 真 `ps5_control_node.py`，用
   与桥相同格式的 UDP 包：
   - PASSIVE 下 `L2+X` → `L2+X -> StandUp Action goal` → `StandUp goal accepted` → `StandUp finished:
     success=True message="stand_up stable; main motion model (slot 'rl') active"`；
   - RL locomotion 下**再按 `L2+X`** → `L2+X in RL / locomotion -> FIXEDDOWN (command=2, down)`
     → 日志 `Switched from rl to fixed down`；node 收到 `fsm_state: fixed down`；
   - `fixed down` 下**再按 `L2+X`** → 第二次 `StandUp finished: success=True` → RL locomotion；
   - `L2+O` → `L2+O -> PASSIVE (command=1)` → 日志 `Switched from rl to passive`；
   - 左摇杆推到满 (`ly=1.0`，节点映射 `vx=0.6`) 4 s：base x `-0.167 → +0.923`（**dx≈1.09 m**），
     z≈0.406–0.407 m，无跌倒（此前运动链路测试）；
   - 节点在 UDP 丢失 >0.35 s 时会解零 twist；合成测试中间隔超过 0.35 s 时确实出现该 warning。
4. **L2+X 状态相关切换全流程**（MuJoCo、合成 UDP、真 node）：
   `PASSIVE --L2+X--> StandUp success → RL locomotion --L2+X--> FIXEDDOWN --L2+X--> StandUp success
   → RL locomotion --L2+O--> PASSIVE`，全部通过；日志确认 `fsm_state: passive → rl → fixed down → rl`
   与两次 `StandUp finished: success=True`。
5. 一键脚本 `bash scripts/run_ps5_joystick.sh`（默认模式）实测：自动检测并启动
   `go2_description + walk_natural + stand_up` 栈、Windows HID bridge（WSL interop → 直接
   Windows `python.exe` → UDP）和 WSL node；node 日志 `PS5 bridge connected` /
   `PS5 control active`；收到 Ctrl+C 后 node、Windows bridge python、`ros2_control_node`、
   `unitree_mujoco` 均被清理（WSL + Windows 侧都无残留进程）。
6. 真实手柄的**空闲 HID 读取 + UDP 到 node** 已验证；**物理按键 L2+X 的按下** 没有在自动测试
   中按压（按键状态用合成包验证）。桥的按键字段按上面的 DualSense HID 规范解析；请实际按一次
   L2+X 确认：桥会打印 `buttons=L2,Cross(X)`。
   PASSIVE 首次按：node 应打印 `L2+X -> StandUp Action goal`；站立/行走中再按：应打印
   `L2+X in RL / locomotion -> FIXEDDOWN (command=2, down)`；趴下后再按：应再次出现 StandUp 日志。
7. 本轮静态契约新增 `test_ps5_control_contract`（脚本/映射常量/启动器/文档存在，并检查
   `fsm_state` 订阅和状态相关 L2+X 分支），20 静态 + 12 集成 = **32 项 pytest**；gtest 仍 45/38。

## 诊断与限制

- **如果 L2+X 没反应**：先看 Windows 桥是否打印 `L2,Cross(X)`；
  - 没有 → 按键位/JOY 映射问题，把 `[PS5] buttons=...` 那一行发我；
  - 有但 node 没日志 → 检查 node 是否在跑、`ROS_DOMAIN_ID` 是否一致、UDP 39876 是否被占用
    （node 启动日志会显示监听端口）；WSL IP 是否变了（`hostname -I`，或 `--host`）。
  - node 打印 `L2+X ignored: fsm_state=... not available yet` → 还没收到 controller 状态；
    等日志出现 `fsm_state: passive`（或 `rl`）后再按。若一直收不到，检查 controller 是否
    发布了 `/rl_quadruped_controller/fsm_state` 且 domain 相同。
  - 状态判断：PASSIVE/FIXEDDOWN → 站立；RL（站立/行走/stand_up）→ 趴下。`fixed down` 再按
    L2+X 也会站立；`rl` 阶段即使还在 stand_up，按 L2+X 也会切 FIXEDDOWN 趴下。
- **右摇杆静止漂移**：实测本机右摇杆 raw 中心约 `rx=-0.20, ry=-0.08`；`--deadzone 0.25` 会
  压成 0。如果换手柄/漂移更大，调 `--deadzone 0.30`（会损失一点线性范围）或检查手柄。
- **USB vs 蓝牙**：只验证了 USB 模式（report ID `0x01` / 64 B）；蓝牙报告格式不同，桥会跳过
  非 `0x01` 报告，未测试；若使用蓝牙请先插 USB 或让我再加 BT 解析。
- **WSL IP 变化**：`run_ps5_joystick.sh` 用 `hostname -I` 取第一个 IP 并通过 `--host` 传给桥；
  手动桥会自动调 `wsl.exe ... hostname -I`；不行就 `--host`。
- **自动检测 RL 栈**：脚本先看 `rl_quadruped_controller ... mujoco.launch.py` 进程，再做一次
  3 s 的 `ros2 action list` 检查；DDS 特别慢时可能误判并尝试另起栈（会报错并提示用
  `--no-stack`）。已有栈最稳妥是直接 `--no-stack`。
- **安全**：node 的 UDP 失联只清零 twist，不改变 command（避免误切状态/摔倒）；`L2+O` 才是
  主动 PASSIVE。摇杆值锁存于 controller 的语义不变，桥/NODE 持续发 50 Hz；停止 node/桥后
  最后一条 zero twist 在超时前可能仍有效 0.35 s。无 E-stop 物理按钮映射。
- **范围**：只针对 RL controller（StandUp Action server 只在 RL 控制器里）；guide 控制器没有
  StandUp Action，但 `L2+O`/`L2+Square` 的 command 1/2 仍会被 guide 读取（其语义是
  PASSIVE/FIXEDSTAND）。OCS2 未验证。真机未验证。
- 其它按键、R2、触觉/灯/麦克风、手柄 IMU 未接入；没有改 FSM / 速度语义，只新增手柄入口。
