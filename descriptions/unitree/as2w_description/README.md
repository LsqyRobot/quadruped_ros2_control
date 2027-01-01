# Unitree AS2-W description (official import)

Official Unitree AS2-W (**As2-W**, wheeled quadruped) robot description, imported
verbatim from Unitree's `unitree_ros` repository for AS2-W integration work.

## Source

- Repository: <https://github.com/unitreerobotics/unitree_ros>
- Path: [`robots/as2w_description`](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/as2w_description)
- Source commit: `be7cab11443e37044c0b548a1073b0012f411133` (2026-12-24)
- License: BSD-3-Clause (`LICENSE.unitree_ros`, copied from `unitree_ros/LICENSE`)
- `as2w.urdf` SHA-256: `05da624085b16c91a9223b77872d568d97c44e480d29f3ce6933a9554bfb7d2c`

Files copied without modification:

- `as2w.urdf` — one plain URDF (no xacro)
- `meshes/*.STL` — 18 STL files (16 leg/wheel links + `base_link.STL` + `JT128.STL`), ~30 MB
- `LICENSE.unitree_ros`

## Model facts (parsed from the official URDF)

- 18 links, **26.0 kg** total inertial mass (`base_link` 10.08 kg)
- **16 actuated joints = 12 revolute leg joints + 4 continuous wheel joints**
- URDF joint order: `FL, FR, RL, RR`; wheel joints are named
  `FL_foot`, `FR_foot`, `RL_foot`, `RR_foot` (continuous, axis `0 1 0`, effort 15 N·m,
  velocity 98.47 rad/s)
- Leg joints (no `_joint` suffix in this URDF):
  - `*_hip`: ±0.785 rad, 60 N·m, 25 rad/s
  - front `*_thigh`: −2 … 3.492 rad, 60 N·m, 25 rad/s
  - rear `*_thigh`: −1.3 … 4.19 rad, 60 N·m, 25 rad/s
  - `*_calf`: −2.7677 … −0.8133 rad, 90 N·m, 16.67 rad/s
- One fixed sensor/mount link `JT128` attached to `base_link`

The URDF is plain model data: it has no `package.xml`, no xacro/ros2_control
definitions, no simulator configuration, and **no MuJoCo MJCF**.

## What official Unitree provides (checked 2026-12-26)

| Resource | AS2-W status |
|---|---|
| [`unitree_ros` AS2-W description](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/as2w_description) | **URDF + STL only** (this import) |
| [`unitree_mujoco`](https://github.com/unitreerobotics/unitree_mujoco/tree/main/unitree_robots) | has `as2` (wheel-less 12-DOF) and `go2w`; **no `as2w` MJCF** |
| [`unitree_rl_mjlab`](https://github.com/unitreerobotics/unitree_rl_mjlab) | AS2 tasks; no AS2-W references found |
| [`unitree_sdk2`](https://github.com/unitreerobotics/unitree_sdk2/tree/main/include/unitree/robot/as2) | AS2 C++ sport/audio API; no AS2-W-specific example |
| [`unitree_sdk2_python`](https://github.com/unitreerobotics/unitree_sdk2_python) | AS2 Python API |
| [`unitree_ros2`](https://github.com/unitreerobotics/unitree_ros2) | no AS2/AS2-W references found |

Official docs:

- AS2 SDK Development Guide: <https://support.unitree.com/home/en/AS2_SDK_Development_Guide>
- AS2 SDK download / model links: <https://support.unitree.com/home/en/AS2_SDK_Development_Guide/get_sdk>
- Low-level service (`rt/lowcmd` / `rt/lowstate`, `unitree_hg` IDL):
  <https://support.unitree.com/home/en/AS2_SDK_Development_Guide/basic_service_interface>
- Wheeled sport service: <https://support.unitree.com/home/en/AS2_SDK_Development_Guide/wheeled_sport>
- A2W quick start (wheeled flow): <https://support.unitree.com/home/zh/A2_SDK_Development_Guide/a2w_quick_start>
- AS2-W product page: <https://www.unitree.com/cn/As2-W>

## Local wheel and arm experiment

The [wheel-arm controller](../../../controllers/ocs2_wheel_arm_controller/README.md) reads this
URDF and the visual meshes without modifying them. It adds a custom six-axis research arm and
generates separate MuJoCo and Webots scenes. The [door trials](../../../docs/rsi/wheel_arm.md)
use simulation feedback and do not exercise the Unitree SDK.

## Future AS2-W training results layout

Training outputs should live inside this description package, not in the controller
package, so the launch command stays the same:

```text
descriptions/unitree/as2w_description/
  config/
    robot_control.yaml            # AS2-W controller params (to be added with integration)
    onnx/<model_folder>/          # default inference type
      config.yaml
      <weights>.onnx
    pytorch/<model_folder>/       # optional TorchScript backend
      config.yaml
      <weights>.pt
    mnn/<model_folder>/           # optional MNN backend
      config.yaml
      <weights>.mnn
```

`inference_backend` in this package's `robot_control.yaml` (global, default `onnx`; or
`policy_models.<slot>.inference_backend` = `onnx`/`pytorch`/`torch`/`mnn`) selects the type
directory **at initialization only**; there is no runtime backend switch or reload.
Adding a model means adding `<model_folder>` under the selected type directory and a
`policy_models.<slot>.folder` entry in `robot_control.yaml`. Slots are discovered dynamically
from `policy_models.<slot>.*` parameter overrides, and the launch command is unchanged.

### Important integration gaps

1. **No official AS2-W MuJoCo MJCF.** Official `unitree_mujoco` only ships the
   wheel-less AS2 model. An AS2-W MJCF/scene must be built from this URDF or
   borrowed from a training/community repo (e.g. the third-party
   [`3156840672/rl_sar`](https://github.com/3156840672/rl_sar) AS2-W branch,
   which documents 16-DOF wheeled configs and an `as2w` MJCF; not official).
2. **AS2 low-level uses `unitree_hg`**, not the `unitree_go` IDL used by the
   current Go2 `hardware_unitree_sdk2` (`LowCmd_` / `LowState_`). An AS2/AS2-W
   hardware interface (or adapter) with wheel motor indices/modes is required.
3. **Controller action/observation semantics are still quadruped position-only.**
   Since v0.0.7 the RL controller's DOF count is config-driven (`joints` in
   `robot_control.yaml`; manifest `num_of_dofs` must match), and the observation/
   action/command buffers and shared fixed states are dynamically sized. However
   every policy action is still interpreted as a joint position target. AS2-W
   needs 16 joints and mixed actions: 12 leg position targets plus 4 wheel
   **velocity** commands (community AS2-W reference uses wheel `kp=0`, `kd=1`,
   `action_scale=8.0`; verify against the actual training manifest), plus wheel
   speed/contact observation terms and per-joint-group command semantics. Those
   parts still need to be added.
4. **No xacro/ros2_control for AS2-W.** The Go2 xacro/hardware interfaces and
   `robot_control.yaml` need an AS2-W equivalent (16 joints, wheel interfaces,
   `robot_pkg`, default pose, gains, torque limits).
5. **Trained skills still need assets/manifests.** The user-trained recovery
   stand-up, stair climbing, high-platform jump and blind locomotion policies
   must be exported (TorchScript/ONNX/MNN) with their manifest
   (`joint_order`, `default_dof_pos`, observations/history, action scales,
   `rl_kp/kd`, torque limits, wheel action semantics) before integration and
   verification. See the AS2-W section in [`todo.md`](../../../todo.md).
