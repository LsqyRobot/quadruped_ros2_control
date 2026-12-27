#!/usr/bin/env bash
# Open the Go2 RL FSM Control rqt page (v0.0.6: StandUp Action / damping / down / RL velocity).
# Terminal 1 should already run the RL controller bringup, e.g.:
#   ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description use_rviz:=false
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

echo "==> Opening rqt RL FSM Control (StandUp Action /rl_quadruped_controller/stand_up; /control_input; fsm_state + rl_phase)"
exec ros2 run rqt_gui rqt_gui -s RlFsmControl "$@"
