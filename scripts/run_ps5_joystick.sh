#!/usr/bin/env bash
# One-command PS5 DualSense joystick control for Go2.
#
#   bash scripts/run_ps5_joystick.sh
#
# Default behaviour:
#   1. If no Go2 RL stack is detected, start MuJoCo + rl_quadruped_controller
#      (go2_description, walk_natural, headless) and wait for the StandUp Action.
#   2. Start the Windows-side DualSense HID bridge automatically via WSL interop
#      (PowerShell -> Windows Python -> ps5_bridge_windows.py -> UDP 39876).
#   3. Run the WSL PS5 node in the foreground; its logs are shown and saved to
#      build/ps5_joystick/node.log.
#   Ctrl+C stops the node, the bridge and (if this script started it) the RL stack.
#
# Options:
#   --no-stack     Do not check/start the Go2 RL stack (assume it is already running).
#   --no-bridge    Do not launch the Windows bridge (run run_ps5_bridge_windows.cmd manually).
#   --rviz         Start the RL stack with RViz (default: headless).
#   --port N       UDP port for node + bridge (default 39876).
#   --help         Show this help.
# Any other argument is forwarded to scripts/run_ps5_control.sh
# (e.g. --vx-max 0.6 --vy-max 0.4 --rz-max 0.6 --deadzone 0.25 --timeout 0.35).
#
# Controls: left stick Y = vx forward/back; left stick X = vy left/right;
# right stick X = rz (left = CCW); L2+Cross(X) = StandUp Action;
# L2+Circle(O) = PASSIVE; L2+Square = FIXEDDOWN; L2+Triangle = cancel StandUp.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

NO_STACK=0
NO_BRIDGE=0
USE_RVIZ=0
PORT=39876
NODE_ARGS=()

usage() {
  awk 'NR==1 {next} /^#/ {sub(/^# ?/, ""); print; next} {exit}' "$0"
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --no-stack) NO_STACK=1; shift ;;
    --no-bridge) NO_BRIDGE=1; shift ;;
    --rviz) USE_RVIZ=1; shift ;;
    --port)
      if [ "$#" -lt 2 ]; then echo "ERROR: --port needs a value" >&2; exit 2; fi
      PORT="$2"
      NODE_ARGS+=("--port" "$2")
      shift 2
      ;;
    --port=*)
      PORT="${1#*=}"
      NODE_ARGS+=("$1")
      shift
      ;;
    -h|--help) usage; exit 0 ;;
    --) shift; NODE_ARGS+=("$@"); break ;;
    *) NODE_ARGS+=("$1"); shift ;;
  esac
done

OUT="${PS5_JOYSTICK_LOG_DIR:-${SCRIPT_DIR}/../build/ps5_joystick}"
mkdir -p "$OUT"
STACK_LOG="${OUT}/stack.log"
NODE_LOG="${OUT}/node.log"
BRIDGE_LOG="${OUT}/bridge.log"
STACK_PID=""
BRIDGE_PID=""
NODE_STARTED=0

cleanup() {
  trap - EXIT INT TERM
  if [ -n "${BRIDGE_PID}" ] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    kill -TERM "${BRIDGE_PID}" 2>/dev/null || true
  fi
  if [ "${NODE_STARTED}" -eq 1 ]; then
    pkill -f 'scripts/tools/ps5_control_node.py' 2>/dev/null || true
    pkill -f 'scripts/run_ps5_control.sh' 2>/dev/null || true
  fi
  if [ -n "${STACK_PID}" ] && kill -0 "${STACK_PID}" 2>/dev/null; then
    kill -INT "${STACK_PID}" 2>/dev/null || true
    for _ in $(seq 1 80); do
      kill -0 "${STACK_PID}" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "${STACK_PID}" 2>/dev/null; then
      kill -TERM "${STACK_PID}" 2>/dev/null || true
    fi
    wait "${STACK_PID}" 2>/dev/null || true
  fi
  if [ "${STACK_STARTED:-0}" -eq 1 ]; then
    # ros2 launch cleanup can leave unitree_mujoco alive on WSL; stop what we started.
    pkill -x unitree_mujoco 2>/dev/null || true
    pkill -f 'ros2_control_node' 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "==> PS5 DualSense joystick for Go2 RL"
echo "    logs: ${OUT}/{stack,node,bridge}.log"

# ---------------------------------------------------------------- 1) RL stack
STACK_STARTED=0
if [ "${NO_STACK}" -eq 0 ]; then
  if pgrep -f 'rl_quadruped_controller.*mujoco.launch.py' >/dev/null 2>&1 || \
     { timeout 3 ros2 action list 2>/dev/null | grep -q '/rl_quadruped_controller/stand_up'; }; then
    echo "==> Reusing the already-running Go2 RL stack / StandUp action server"
  else
    RVIZ_ARG="use_rviz:=false"
    [ "${USE_RVIZ}" -eq 1 ] && RVIZ_ARG="use_rviz:=true"
    echo "==> Starting Go2 RL stack: go2_description + walk_natural + stand_up (${RVIZ_ARG})"
    ros2 launch rl_quadruped_controller mujoco.launch.py \
      pkg_description:=go2_description "${RVIZ_ARG}" > "${STACK_LOG}" 2>&1 &
    STACK_PID=$!
    STACK_STARTED=1
    READY=0
    for _ in $(seq 1 900); do
      if grep -q 'StandUp action server ready' "${STACK_LOG}" 2>/dev/null; then READY=1; break; fi
      if ! kill -0 "${STACK_PID}" 2>/dev/null; then break; fi
      sleep 0.1
    done
    if [ "${READY}" -ne 1 ]; then
      echo "ERROR: Go2 RL stack did not become ready; log tail:" >&2
      tail -30 "${STACK_LOG}" >&2 || true
      echo "       If a stack is already running, retry with: bash scripts/run_ps5_joystick.sh --no-stack" >&2
      exit 1
    fi
    echo "    stack ready (log: ${STACK_LOG})"
  fi
else
  echo "==> --no-stack: assuming the Go2 RL stack is already running"
fi

# --------------------------------------------------------- 2) Windows HID bridge
if [ "${NO_BRIDGE}" -eq 0 ]; then
  WIN_BRIDGE="$(wslpath -w "${SCRIPT_DIR}/ps5_bridge_windows.py" 2>/dev/null || true)"
  POWERSHELL="${PS5_WINDOWS_POWERSHELL:-/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe}"
  if [ ! -x "${POWERSHELL}" ]; then
    POWERSHELL="$(command -v powershell.exe 2>/dev/null || true)"
  fi
  WSL_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
  if [ -n "${WIN_BRIDGE}" ] && [ -n "${POWERSHELL}" ] && [ -x "${POWERSHELL}" ]; then
    HOST_ARGS=""
    [ -n "${WSL_IP}" ] && HOST_ARGS="--host ${WSL_IP}"
    echo "==> Starting Windows DualSense HID bridge -> UDP ${PORT} (WSL IP ${WSL_IP:-auto})"
    # shellcheck disable=SC2086
    "${POWERSHELL}" -NoProfile -Command "& python '${WIN_BRIDGE}' --port ${PORT} ${HOST_ARGS}" \
      > "${BRIDGE_LOG}" 2>&1 &
    BRIDGE_PID=$!
    sleep 1.5
    if kill -0 "${BRIDGE_PID}" 2>/dev/null; then
      echo "    Windows bridge started (log: ${BRIDGE_LOG})"
    else
      echo "    WARN: Windows bridge exited (Python/controller missing?); see ${BRIDGE_LOG}" >&2
      tail -5 "${BRIDGE_LOG}" >&2 || true
      BRIDGE_PID=""
    fi
  else
    echo "WARN: cannot launch the Windows bridge from WSL (PowerShell/Python interop unavailable)." >&2
    echo "      Run scripts/run_ps5_bridge_windows.cmd on Windows, or use --no-bridge." >&2
  fi
else
  echo "==> --no-bridge: start scripts/run_ps5_bridge_windows.cmd on Windows manually"
fi

# ------------------------------------------------------------ 3) WSL ROS2 node
echo "==> Starting WSL PS5 joystick node (Ctrl+C stops node/bridge/stack)"
echo "    mapping: left stick=vx/vy, right stick X=rz;"
echo "             L2+X=StandUp, L2+O=PASSIVE, L2+Square=FIXEDDOWN, L2+Triangle=cancel"
echo "    node log: ${NODE_LOG} | bridge log: ${BRIDGE_LOG}"
NODE_STARTED=1
set +e
bash "${SCRIPT_DIR}/run_ps5_control.sh" "${NODE_ARGS[@]}" 2>&1 | tee "${NODE_LOG}"
NODE_RC=${PIPESTATUS[0]}
set -e
echo "==> PS5 node exited (rc=${NODE_RC})"
exit "${NODE_RC}"
