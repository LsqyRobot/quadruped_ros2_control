#!/usr/bin/env bash
# Launch controller_manager + unitree_guide_controller + broadcasters (+ RViz).
# Start run_mujoco.sh first in another terminal.
#
# Examples:
#   bash scripts/run_control.sh                    # with RViz, single-threaded executor (default)
#   bash scripts/run_control.sh use_rviz:=false    # headless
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
