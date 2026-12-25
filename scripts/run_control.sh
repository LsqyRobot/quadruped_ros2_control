#!/usr/bin/env bash
# Launch controller_manager + unitree_guide_controller + broadcasters (+ RViz).
# Start run_mujoco.sh first in another terminal.
#
# Examples:
#   bash scripts/run_control.sh                    # with RViz
#   bash scripts/run_control.sh use_rviz:=false    # headless
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

echo "==> Starting ROS2 control (Go2 / unitree_guide_controller)"
exec ros2 launch unitree_guide_controller mujoco.launch.py \
  pkg_description:=go2_description \
  "$@"
