#!/usr/bin/env bash
# v0.0.6 demo: generate random fallen Go2 poses and call the StandUp action
# from each one in MuJoCo, using the real rl_quadruped_controller FSM.
#
#   bash scripts/run_random_pose_demo.sh                 # 3 poses, seed 20261227
#   RANDOM_POSE_SEED=101 RANDOM_POSE_COUNT=2 bash scripts/run_random_pose_demo.sh
#
# Requirements: scripts/build.sh done, WSLg/DISPLAY, xdotool (Load key click).
# It starts its own simulator + controller on ROS_DOMAIN_ID (default 55; the
# unitree DDS bridge stays on domain 1) and writes artifacts under
# build/fallen_pose_demo/ and build/random_pose_demo/.
set -uo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"
# shellcheck source=env.sh
source scripts/env.sh

export ROS_DOMAIN_ID="${RANDOM_POSE_DEMO_ROS_DOMAIN:-55}"
SEED="${RANDOM_POSE_SEED:-20261227}"
COUNT="${RANDOM_POSE_COUNT:-3}"
POSE_ROOT="${RANDOM_POSE_SCENE_OUT:-${REPO_ROOT}/build/fallen_pose_demo}"
RUN_ROOT="${RANDOM_POSE_DEMO_OUT:-${REPO_ROOT}/build/random_pose_demo}"

echo "==> random-fall StandUp demo: seed=${SEED} count=${COUNT} ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
python3 "${REPO_ROOT}/scripts/tools/gen_fallen_pose_scene.py" \
  --seed "${SEED}" --count "${COUNT}" --out "${POSE_ROOT}" || exit 2

# Clean stale instances of the demo stack (it owns this domain/simulator).
pkill -x unitree_mujoco 2>/dev/null || true
pkill -f 'controller_manager/ros2_control_node' 2>/dev/null || true
pkill -f 'rl_quadruped_controller/mujoco.launch.py' 2>/dev/null || true
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
sleep 1

rc=0
for i in $(seq 0 $((COUNT - 1))); do
  name=$(printf 'pose_%02d' "$i")
  scene="${POSE_ROOT}/${name}/scene.xml"
  if [ ! -f "${scene}" ]; then
    echo "missing ${scene}" >&2
    rc=1
    continue
  fi
  echo
  echo "========== ${name} =========="
  if python3 "${REPO_ROOT}/scripts/tools/random_pose_standup_demo.py" \
      --scene "${scene}" --out "${RUN_ROOT}/${name}"; then
    echo "--> ${name}: OK"
  else
    echo "--> ${name}: FAILED"
    rc=1
  fi
  sleep 0.5
done

echo
echo "Artifacts: ${RUN_ROOT}/<pose>/metrics.json (control.log / mujoco logs beside it)"
echo "Results summary:"
python3 - "${RUN_ROOT}" "${COUNT}" <<'PY'
import json, sys
from pathlib import Path
root = Path(sys.argv[1]); count = int(sys.argv[2])
for i in range(count):
    name = f'pose_{i:02d}'
    p = root / name / 'metrics.json'
    if not p.exists():
        print(f'  {name}: no metrics'); continue
    d = json.loads(p.read_text())
    a = d.get('action', {})
    print(f"  {name}: success={d.get('success')} action={a.get('elapsed_s')}s "
          f"last={a.get('last')} post_falls={d.get('post_success_fall_detected')} "
          f"error={d.get('error')}")
PY
exit "${rc}"
