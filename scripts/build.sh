#!/usr/bin/env bash
# Build the v0.0.1 MuJoCo core stack for ROS2 Humble.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

cd "${REPO_ROOT}"

echo "==> Building ROS2 Humble MuJoCo core stack in ${REPO_ROOT}"
echo "    ROS_DISTRO=${ROS_DISTRO:-<unset>} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset>}"

colcon build \
  --symlink-install \
  --packages-up-to \
    unitree_guide_controller \
    hardware_unitree_sdk2 \
    keyboard_input \
    go2_description \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo
echo "==> Build complete. Activate the workspace in a new terminal with:"
echo "    source ${REPO_ROOT}/scripts/env.sh"
echo "    bash ${REPO_ROOT}/scripts/run_mujoco.sh"
