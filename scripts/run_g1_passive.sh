#!/usr/bin/env bash
# Launch Unitree G1 29-DoF in MuJoCo with the RL controller in PASSIVE-only mode.
# No policy model is loaded; the controller ignores command input and stays PASSIVE.
# Usage: bash scripts/run_g1_passive.sh [extra ros2 launch args, e.g. use_rviz:=true]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

# G1's unitree_hg LowState is 2092 bytes. In WSL, CycloneDDS does not deliver
# it cross-process over loopback 'lo' (Go2's 1180-byte LowState works). Use a
# multicast-capable interface for both the simulator and HardwareUnitreeG1.
if [ -z "${G1_DDS_INTERFACE:-}" ]; then
  G1_DDS_INTERFACE="$(ip -4 route show default 2>/dev/null | awk '{for (i = 1; i <= NF; ++i) if ($i == "dev") {print $(i + 1); exit}}')"
fi
if [ -z "${G1_DDS_INTERFACE:-}" ]; then
  echo "ERROR: no default-route interface found; set G1_DDS_INTERFACE (e.g. eth4)" >&2
  exit 1
fi
export G1_DDS_INTERFACE

echo "==> G1 29-DoF passive-only: unitree_mujoco (g1) + rl_quadruped_controller (PASSIVE, no policy)"
echo "    Unitree DDS interface=${G1_DDS_INTERFACE}, domain=1 (override with G1_DDS_INTERFACE)"
exec ros2 launch quadruped_bringup mujoco.launch.py \
  pkg_description:=g1_description \
  controller:=rl_quadruped_controller \
  sim_robot:=g1 \
  sim_interface:="${G1_DDS_INTERFACE}" \
  use_rviz:=false \
  "$@"
