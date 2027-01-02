#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
for arg in "$@"; do
  case "$arg" in
    -h|--help) exec python3 scripts/rsi/industrial_arms/run.py --help ;;
    --models) exec bash scripts/build_industrial_arm.sh --models ;;
  esac
done
source scripts/industrial_arm_env.sh
root="$ARM_LAB_DIR"
stamp="$root/build/.arm_built"
models_ready() {
  local name
  for name in ur5 irb120; do
    [[ -s "$root/models/$name/$name.urdf" && -s "$root/models/$name/scene.xml" &&
       -s "$root/models/$name/view.xml" && -s "$root/models/$name.zip" ]] || return 1
  done
}
if [[ ! -f "$stamp" || "$(cat "$stamp")" != "$ARM_OCS2_PREFIX" ]] ||
   ! compgen -G "$root/build/industrial_arm_native*.so" >/dev/null ||
   ! models_ready ||
   [[ -n "$(find controllers/ocs2_industrial_arm_controller scripts/build_industrial_arm.sh \
     scripts/rsi/industrial_arms/{assets.py,assets.lock.json,ur5.urdf.xacro,scene.py} \
     -type f ! -name '*.md' -newer "$stamp" -print -quit)" ]]; then
  bash scripts/build_industrial_arm.sh
  source scripts/industrial_arm_env.sh
fi
exec python3 scripts/rsi/industrial_arms/run.py "$@"
