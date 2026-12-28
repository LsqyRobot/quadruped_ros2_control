#!/usr/bin/env bash
# Headless Webots R2025a smoke test: launch -> controllers active -> StandUp Action -> RL locomotion.
# Requires Webots R2025a and webots_ros2_control/driver (see docs/webots.md).
set -uo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh" >/dev/null 2>&1

OUT_DIR="${REPO_ROOT}/build/webots_smoke"
mkdir -p "${OUT_DIR}"
# Webots launch defaults to simulation time (/clock via Ros2Supervisor).
# Set WEBOTS_USE_SIM_TIME=false to exercise the wall-clock fallback.
WEBOTS_USE_SIM_TIME="${WEBOTS_USE_SIM_TIME:-true}"
LOG="${OUT_DIR}/webots_launch.log"
ACTION_LOG="${OUT_DIR}/standup_action.log"

cleanup() {
  pkill -f 'webots_quadruped_hardware webots.launch.py' 2>/dev/null || true
  pkill -f 'webots-controller --robot-name=go2' 2>/dev/null || true
  pkill -f '/opt/ros/humble/lib/webots_ros2_driver/driver' 2>/dev/null || true
  pkill -f '/usr/local/webots/bin/webots-bin' 2>/dev/null || true
}

# Kill only a previous run of this smoke stack (same patterns as the launch docs).
cleanup
sleep 1
trap cleanup EXIT

echo "==> starting headless Webots stack (log: ${LOG})"
# The spawner waits up to 120 s for controller_manager and 60 s for each
# service call because WSL2 FastDDS discovery can be slow; leave room for it.
setsid bash -c "timeout 240s ros2 launch webots_quadruped_hardware webots.launch.py gui:=false odometer_log:=true use_sim_time:=${WEBOTS_USE_SIM_TIME}" \
  > "${LOG}" 2>&1 < /dev/null &

READY=0
for _ in $(seq 1 180); do
  if grep -q 'StandUp action server ready' "${LOG}" 2>/dev/null; then
    READY=1
    break
  fi
  sleep 1
done
if [ "${READY}" -ne 1 ]; then
  echo "FAIL: StandUp action server did not become ready within 180 s" >&2
  tail -60 "${LOG}" >&2 || true
  exit 1
fi

echo "==> controllers:"
timeout 8 ros2 control list_controllers 2>&1 | tee "${OUT_DIR}/controllers.log" | tail -6

echo "==> sending StandUp Action from PASSIVE"
timeout 60 ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp '{}' --feedback > "${ACTION_LOG}" 2>&1
ACTION_RC=$?

if [ "${ACTION_RC}" -ne 0 ] \
   || ! grep -q 'Goal finished with status: SUCCEEDED' "${ACTION_LOG}" \
   || ! grep -q 'StandUp action succeeded' "${LOG}"; then
  echo "FAIL: Webots StandUp smoke did not reach SUCCEEDED (action rc=${ACTION_RC})" >&2
  tail -30 "${ACTION_LOG}" >&2 || true
  tail -20 "${LOG}" >&2 || true
  exit 1
fi
# walk_natural v11 starts slowly in Webots: 3 s gave only ~0.07 m; 8 s reaches
# ~0.8 m in the same direction, so the smoke uses 8 s for v11.
echo "==> StandUp succeeded; checking /control_input vx walk + stop"
WALK_LOG="${OUT_DIR}/walk_probe.log"
timeout 60 python3 "${REPO_ROOT}/scripts/tools/webots_control_probe.py" \
  --log "${LOG}" --vx 0.5 --walk-seconds 8.0 > "${WALK_LOG}" 2>&1
WALK_RC=$?
if [ "${WALK_RC}" -eq 0 ] && grep -q 'WEBOTS_WALK_OK' "${WALK_LOG}"; then
  echo "==> PASS: Webots RL StandUp + /control_input vx walk + stop succeeded"
  grep -E "initialized:|Configured and activated|Stand-up stable|action succeeded|Goal finished|start odometer|end odometer|WEBOTS_WALK_OK|state after stop" \
    "${LOG}" "${ACTION_LOG}" "${WALK_LOG}" | tail -16
  echo "logs: ${LOG} ; ${ACTION_LOG} ; ${WALK_LOG}"
  exit 0
fi

echo "FAIL: Webots /control_input walk probe failed (rc=${WALK_RC})" >&2
cat "${WALK_LOG}" >&2 || true
tail -30 "${LOG}" >&2 || true
exit 1
