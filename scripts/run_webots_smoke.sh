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
setsid bash -c "timeout 100s ros2 launch webots_quadruped_hardware webots.launch.py gui:=false" \
  > "${LOG}" 2>&1 < /dev/null &

READY=0
for _ in $(seq 1 70); do
  if grep -q 'StandUp action server ready' "${LOG}" 2>/dev/null; then
    READY=1
    break
  fi
  sleep 1
done
if [ "${READY}" -ne 1 ]; then
  echo "FAIL: StandUp action server did not become ready within 70 s" >&2
  tail -40 "${LOG}" >&2 || true
  exit 1
fi

echo "==> controllers:"
timeout 8 ros2 control list_controllers 2>&1 | tee "${OUT_DIR}/controllers.log" | tail -6

echo "==> sending StandUp Action from PASSIVE"
timeout 45 ros2 action send_goal /rl_quadruped_controller/stand_up \
  control_input_msgs/action/StandUp '{}' --feedback > "${ACTION_LOG}" 2>&1
ACTION_RC=$?

if [ "${ACTION_RC}" -eq 0 ] \
   && grep -q 'Goal finished with status: SUCCEEDED' "${ACTION_LOG}" \
   && grep -q 'StandUp action succeeded' "${LOG}"; then
  echo "==> PASS: Webots RL StandUp succeeded"
  grep -E "initialized:|Configured and activated|Stand-up stable|action succeeded|Goal finished" \
    "${LOG}" "${ACTION_LOG}" | tail -12
  echo "logs: ${LOG} ; ${ACTION_LOG}"
  exit 0
fi

echo "FAIL: Webots StandUp smoke did not reach SUCCEEDED (action rc=${ACTION_RC})" >&2
tail -30 "${ACTION_LOG}" >&2 || true
tail -20 "${LOG}" >&2 || true
exit 1
