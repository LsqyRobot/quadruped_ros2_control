#!/usr/bin/env bash
# Headless end-to-end smoke test: unitree_mujoco + ROS2 Humble control stack.
#
# It starts its own simulator/control processes and stops them again.
# No unitree_mujoco instance may be running (Unitree DDS domain 1 is fixed by
# the Go2 xacro). ROS2 uses an isolated domain (42 by default) so an existing
# ROS2 terminal on the default domain does not disturb the test.
#
#   bash scripts/verify_mujoco_sim.sh
#   QUADRUPED_VERIFY_ROS_DOMAIN_ID=77 bash scripts/verify_mujoco_sim.sh
#
# Logs + summary.json are written to build/verify_v001/.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

export ROS_DOMAIN_ID="${QUADRUPED_VERIFY_ROS_DOMAIN_ID:-42}"
echo "==> MuJoCo E2E verification (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, Unitree DDS domain=1)"

exec python3 "${SCRIPT_DIR}/verify_mujoco_sim.py" "$@"
