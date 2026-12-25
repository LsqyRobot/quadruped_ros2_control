#!/usr/bin/env bash
# Launch the Unitree MuJoCo Go2 simulator (Unitree SDK2 / CycloneDDS side).
# Run this in its own terminal before run_control.sh.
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
echo "==> unitree_mujoco: go2 | DDS interface=lo | domain_id=1"
echo "    config: ${SIM_DIR}/config.yaml"
exec "${SIM_BIN}" -r go2 -n lo -i 1 "$@"
