#!/usr/bin/env bash
# The independent overlay is opt-in. No robot DDS bridge is started.
set -eo pipefail
cd "$(dirname "$0")/.."
root="${WHEEL_ARM_BUILD_DIR:-$PWD/build/rsi/door}"
if [[ "${1:-}" != --help && "${1:-}" != -h ]]; then
  stamp="$root/install/.wheel_arm_built"
  if [[ ! -x "$root/install/lib/ocs2_wheel_arm_controller/door_trial" || ! -e "$stamp" ]] ||
     [[ -n "$(find controllers/ocs2_wheel_arm_controller scripts/build_wheel_arm.sh scripts/rsi/door/{model,arm_visual}.py \
        descriptions/unitree/as2w_description/as2w.urdf -type f ! -name '*.pyc' ! -name '*.md' -newer "$stamp" -print -quit)" ]]; then
    bash scripts/build_wheel_arm.sh
  fi
  source scripts/wheel_arm_env.sh
fi
exec python3 scripts/rsi/door/run.py "$@"
