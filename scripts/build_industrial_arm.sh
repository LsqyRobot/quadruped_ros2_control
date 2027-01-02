#!/usr/bin/env bash
# Dedicated build only. No colcon overlay or controller manager changes.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/industrial_arm_env.sh
root="$ARM_LAB_DIR"
mkdir -p "$root"/{build,models,logs}
python3 scripts/rsi/industrial_arms/scene.py
if [[ "${1:-}" == --models ]]; then exit 0; fi
if [[ ! -e "$ARM_OCS2_PREFIX/lib/libocs2_ddp.so" ]]; then
  if [[ "$ARM_OCS2_PREFIX" != "$(realpath -m "${WHEEL_ARM_BUILD_DIR:-$PWD/build/rsi/door}/deps/install")" ]]; then
    echo "Missing OCS2 DDP in ARM_OCS2_PREFIX: $ARM_OCS2_PREFIX" >&2
    exit 1
  fi
  bash scripts/build_wheel_arm.sh --deps-only
fi
cmake -S controllers/ocs2_industrial_arm_controller -B "$root/build" \
  -Dmujoco_DIR="${mujoco_DIR:-$PWD/build/conan}" -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE="$(command -v python3)"
cmake --build "$root/build" --parallel "${ARM_JOBS:-2}"
python3 -c 'from motion import Arm, HOME; [Arm(name) for name in HOME]'
printf '%s\n' "$ARM_OCS2_PREFIX" > "$root/build/.arm_built"
