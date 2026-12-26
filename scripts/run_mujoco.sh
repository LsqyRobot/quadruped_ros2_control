#!/usr/bin/env bash
# Launch the Unitree MuJoCo Go2 simulator (Unitree SDK2 / CycloneDDS side)
# standalone. Normal use is one command: scripts/run_control.sh (or
# ros2 launch <controller> mujoco.launch.py), which starts the simulator too.
# Keep this script for simulator-only debugging / tests.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

DEPS_ROOT="${QUADRUPED_DEPS_ROOT:-${HOME}/quadruped_deps}"
SIM_DIR="${DEPS_ROOT}/unitree_mujoco/simulate"
SIM_BIN="${SIM_DIR}/build/unitree_mujoco"

if [ ! -x "${SIM_BIN}" ]; then
  echo "unitree_mujoco was not found at ${SIM_BIN}" >&2
  echo "Run: bash ${SCRIPT_DIR}/setup_env.sh" >&2
  exit 1
fi

if [ -z "${DISPLAY:-}" ]; then
  echo "No DISPLAY is available; MuJoCo needs WSLg or another X server." >&2
  echo "Start WSLg (Windows 11) or set DISPLAY before running this script." >&2
  exit 1
fi

cd "${SIM_DIR}"
BRIDGE_RATE="$(sed -n 's/^bridge_rate_hz:[[:space:]]*\([0-9][0-9]*\).*/\1/p' "${SIM_DIR}/config.yaml" | head -n 1 || true)"
BRIDGE_RATE="${BRIDGE_RATE:-500}"
echo "==> unitree_mujoco: go2 | DDS interface=lo | domain_id=1 | bridge_rate=${BRIDGE_RATE} Hz"
echo "    config: ${SIM_DIR}/config.yaml"
# Pass the configured rate explicitly: a pre-v0.0.3 binary will reject
# --bridge_rate (clear signal to rerun setup_env.sh) instead of silently
# running a 1000 Hz bridge against a 500 Hz controller_manager.
exec "${SIM_BIN}" -r go2 -n lo -i 1 --bridge_rate "${BRIDGE_RATE}" "$@"
