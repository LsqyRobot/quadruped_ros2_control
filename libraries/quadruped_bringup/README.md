# quadruped_bringup

Shared **one-command** MuJoCo + `ros2_control` bringup for the Go2 controller
plugins in this repository.

```bash
source scripts/env.sh   # once per terminal: ROS2 Humble + Conan environment
ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description
# or:
ros2 launch rl_quadruped_controller  mujoco.launch.py pkg_description:=go2_description
ros2 launch ocs2_quadruped_controller mujoco.launch.py pkg_description:=go2_description
```

OCS2 is an optional legacy entry: its controller/config/wrapper are kept, but
current validation runs only the guide and RL controllers and does not start OCS2.

The controller package's `mujoco.launch.py` is a thin wrapper around this
package; the selected controller is still loaded as a normal `controller_manager`
plugin from `robot_control.yaml`. Only the selected controller is spawned.
All three wrappers start the simulator by default, so no second terminal is
needed.

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `pkg_description` | `go2_description` | robot description package |
| `controller` | `unitree_guide_controller` | controller plugin to spawn (`unitree_guide_controller`, `ocs2_quadruped_controller`, `rl_quadruped_controller`) |
| `start_sim` | `true` | start external `unitree_mujoco`; use `false` when a simulator is already running |
| `sim_robot` | `go2` | robot passed to unitree_mujoco (`-r`) |
| `sim_domain_id` / `sim_interface` | `1` / `lo` | Unitree DDS arguments (`-i` / `-n`), must match hardware xacro |
| `bridge_rate_hz` | `500` | unitree_mujoco LowState bridge rate; keep equal to `controller_manager.update_rate` |
| `sim_startup_delay` | `3.0` | seconds between simulator launch and controller stack launch |
| `use_rviz` | `true` (`USE_RVIZ=false` disables) | start RViz |
| `control_executor` | `single` (`CONTROL_EXECUTOR=multi` overrides) | guide controller_manager runner executor; only used for `unitree_guide_controller` |

`unitree_mujoco` is an external dependency installed by `scripts/setup_env.sh`
under `$QUADRUPED_DEPS_ROOT` (default `~/quadruped_deps`). `start_sim:=true`
requires the built simulator binary and WSLg/`DISPLAY`; headless tests launch the
simulator themselves and pass `start_sim:=false`.

The default `bridge_rate_hz:=500` requires the v0.0.3 unitree_mujoco bridge-rate
patch installed by `scripts/setup_env.sh`; the bridge rate is also present in
`unitree_mujoco/simulate/config.yaml` as `bridge_rate_hz`.

## Layout

- `launch/mujoco.launch.py` — shared launch description (sim, description,
  controller_manager, broadcasters, selected controller, optional RViz).
