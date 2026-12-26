#!/usr/bin/env bash
# Launch MuJoCo + controller_manager + unitree_guide_controller + broadcasters (+ RViz)
# in one command. The simulator is started automatically; pass start_sim:=false
# when a unitree_mujoco simulator is already running (tests and debug workflow).
#
# Examples:
#   bash scripts/run_control.sh                    # with RViz + simulator, single-threaded executor
#   bash scripts/run_control.sh use_rviz:=false    # headless
#   bash scripts/run_control.sh start_sim:=false    # attach to an existing simulator
#   bash scripts/run_control.sh control_executor:=multi  # old multi-threaded callback executor
#   CONTROL_EXECUTOR=multi bash scripts/run_control.sh
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

echo "==> Starting ROS2 control (Go2 / unitree_guide_controller)"
exec ros2 launch unitree_guide_controller mujoco.launch.py \
  pkg_description:=go2_description \
  "$@"
