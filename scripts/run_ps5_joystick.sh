#!/usr/bin/env bash
# One-command PS5 DualSense joystick control for Go2.
#
#   bash scripts/run_ps5_joystick.sh
#
# Default behaviour:
#   1. If no Go2 RL stack is detected, start MuJoCo + rl_quadruped_controller
#      (go2_description, walk_natural, headless) and wait for the StandUp Action.
#      With --webots, start the Webots R2025a stack instead (same controller,
#      same /control_input and fsm_state topics). --webots opens the Webots GUI
#      window by default; use --webots-headless for --no-rendering (no window).
#   2. Start the Windows-side DualSense HID bridge automatically via WSL interop
#      (PowerShell -> Windows Python -> ps5_bridge_windows.py -> UDP 39876).
#   3. Run the WSL PS5 node in the foreground; its logs are shown and saved to
#      build/ps5_joystick/node.log.
#   Ctrl+C stops the node, the bridge and (if this script started it) the RL stack.
#
# Options:
#   --no-stack     Do not check/start the Go2 RL stack (assume it is already running).
#   --no-bridge    Do not launch the Windows bridge (run run_ps5_bridge_windows.cmd manually).
#   --rviz         Start the MuJoCo RL stack with RViz (default: headless).
#   --webots       Start the Webots R2025a stack instead of MuJoCo (opens Webots UI).
#   --webots-gui   Alias for --webots (opens Webots UI).
#   --webots-headless  Start/reuse Webots with --no-rendering (no window; smoke/remote).
#   --port N       UDP port for node + bridge (default 39876).
#   --help         Show this help.
# Any other argument is forwarded to scripts/run_ps5_control.sh
# (e.g. --vx-max 0.6 --vy-max 0.4 --rz-max 0.6 --deadzone 0.25 --timeout 0.35).
#
# Controls: left stick Y = vx forward/back; left stick X = vy left/right;
# right stick X = rz (left = CCW); L2+Cross(X) = shared stand/down toggle:
# PASSIVE/FIXEDDOWN -> StandUp Action, RL (standing/walking) -> FIXEDDOWN (down);
# L2+Circle(O) = PASSIVE; L2+Square = FIXEDDOWN; L2+Triangle = cancel StandUp.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

NO_STACK=0
NO_BRIDGE=0
USE_RVIZ=0
SIM="mujoco"
SIM_EXPLICIT=0
WEBOTS_GUI=1
# Webots launch defaults to simulation time; env override for debugging only.
WEBOTS_USE_SIM_TIME="${WEBOTS_USE_SIM_TIME:-true}"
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
    --webots) SIM="webots"; SIM_EXPLICIT=1; WEBOTS_GUI=1; shift ;;
    --webots-gui) SIM="webots"; SIM_EXPLICIT=1; WEBOTS_GUI=1; shift ;;
    --webots-headless) SIM="webots"; SIM_EXPLICIT=1; WEBOTS_GUI=0; shift ;;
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
BRIDGE_STARTED=0
NODE_STARTED=0

cleanup() {
  trap - EXIT INT TERM
  if [ -n "${BRIDGE_PID}" ] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    kill -TERM "${BRIDGE_PID}" 2>/dev/null || true
    for _ in $(seq 1 20); do
      kill -0 "${BRIDGE_PID}" 2>/dev/null || break
      sleep 0.05
    done
    if kill -0 "${BRIDGE_PID}" 2>/dev/null; then
      kill -KILL "${BRIDGE_PID}" 2>/dev/null || true
    fi
  fi
  # Fallback: kill a Windows-side python still running ps5_bridge_windows.py
  # (WSL interop may leave the Python child if only PowerShell was signalled).
  if [ "${BRIDGE_STARTED:-0}" -eq 1 ] && [ -n "${POWERSHELL:-}" ] && [ -x "${POWERSHELL:-}" ]; then
    "${POWERSHELL}" -NoProfile -Command "Get-CimInstance Win32_Process | Where-Object { \$_.Name -eq 'python.exe' -and \$_.CommandLine -like '*ps5_bridge_windows.py*' } | ForEach-Object { Stop-Process -Id \$_.ProcessId -Force }" >/dev/null 2>&1 || true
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
    if [ "${SIM}" = "webots" ]; then
      # ros2 launch cleanup can leave Webots/driver children alive; stop what we started.
      pkill -f 'webots-controller --robot-name=go2' 2>/dev/null || true
      pkill -f '/opt/ros/humble/lib/webots_ros2_driver/driver' 2>/dev/null || true
      pkill -f '/usr/local/webots/bin/webots-bin' 2>/dev/null || true
      pkill -f 'webots_quadruped_hardware webots.launch.py' 2>/dev/null || true
    else
      # ros2 launch cleanup can leave unitree_mujoco alive on WSL; stop what we started.
      pkill -x unitree_mujoco 2>/dev/null || true
      pkill -f 'ros2_control_node' 2>/dev/null || true
    fi
  fi
}
trap cleanup EXIT INT TERM

echo "==> PS5 DualSense joystick for Go2 RL"
echo "    logs: ${OUT}/{stack,node,bridge}.log"

# ---------------------------------------------------------------- 1) RL stack
STACK_STARTED=0
if [ "${NO_STACK}" -eq 0 ]; then
  WEBOTS_STACK_RUNNING=0
  MUJOCO_STACK_RUNNING=0
  pgrep -f 'webots_quadruped_hardware.*webots.launch.py' >/dev/null 2>&1 && WEBOTS_STACK_RUNNING=1
  pgrep -f 'rl_quadruped_controller.*mujoco.launch.py' >/dev/null 2>&1 && MUJOCO_STACK_RUNNING=1
  if [ "${SIM}" = "mujoco" ] && [ "${WEBOTS_STACK_RUNNING}" -eq 1 ] && [ "${MUJOCO_STACK_RUNNING}" -eq 0 ]; then
    echo "==> Detected a running Webots stack; using it (pass --webots to select it explicitly)"
    SIM="webots"
  fi
  if [ "${SIM}" = "webots" ] && [ "${MUJOCO_STACK_RUNNING}" -eq 1 ] && [ "${WEBOTS_STACK_RUNNING}" -eq 0 ]; then
    echo "ERROR: a MuJoCo Go2 RL stack is already running; stop it or omit --webots." >&2
    exit 1
  fi
  # --webots expects a visible window. Do not silently reuse a headless stack:
  # that was the confusing "nothing appeared" case after the earlier default.
  if [ "${SIM}" = "webots" ] && [ "${WEBOTS_STACK_RUNNING}" -eq 1 ] && [ "${SIM_EXPLICIT}" -eq 1 ] && [ "${WEBOTS_GUI}" -eq 1 ]; then
    if ! pgrep -af 'webots_quadruped_hardware.*webots.launch.py' | grep -q 'gui:=true'; then
      echo "ERROR: a headless Webots stack (gui:=false) is already running, so --webots cannot show a window." >&2
      echo "       Ctrl+C that run (or stop its launch), then rerun --webots; use --webots-headless to reuse it." >&2
      exit 1
    fi
  fi
  if [ "${SIM}" = "webots" ] && [ "${WEBOTS_STACK_RUNNING}" -eq 1 ]; then
    echo "==> Reusing the already-running Webots Go2 RL stack / StandUp action server"
  elif [ "${SIM}" = "mujoco" ] && [ "${MUJOCO_STACK_RUNNING}" -eq 1 ]; then
    echo "==> Reusing the already-running MuJoCo Go2 RL stack / StandUp action server"
  elif timeout 3 ros2 action list 2>/dev/null | grep -q '/rl_quadruped_controller/stand_up'; then
    echo "==> Reusing the already-running Go2 RL stack / StandUp action server"
  else
    if [ "${SIM}" = "webots" ]; then
      if [ "${USE_RVIZ}" -eq 1 ]; then
        echo "WARN: --rviz is ignored for Webots (see --webots / --webots-headless)" >&2
      fi
      if [ "${WEBOTS_GUI}" -eq 1 ] && [ -z "${DISPLAY:-}" ]; then
        echo "WARN: DISPLAY is not set; Webots window may fail to open. Use --webots-headless for no window." >&2
      fi
      WEBOTS_GUI_ARG="gui:=false"
      [ "${WEBOTS_GUI}" -eq 1 ] && WEBOTS_GUI_ARG="gui:=true"
      echo "==> Starting Webots Go2 RL stack: go2_description + walk_natural + stand_up (${WEBOTS_GUI_ARG}, use_sim_time:=${WEBOTS_USE_SIM_TIME})"
      ros2 launch webots_quadruped_hardware webots.launch.py "${WEBOTS_GUI_ARG}" "use_sim_time:=${WEBOTS_USE_SIM_TIME}" > "${STACK_LOG}" 2>&1 &
      STACK_PID=$!
      STACK_STARTED=1
      WAIT_ITERS=1800
    else
      RVIZ_ARG="use_rviz:=false"
      [ "${USE_RVIZ}" -eq 1 ] && RVIZ_ARG="use_rviz:=true"
      echo "==> Starting MuJoCo Go2 RL stack: go2_description + walk_natural + stand_up (${RVIZ_ARG})"
      ros2 launch rl_quadruped_controller mujoco.launch.py \
        pkg_description:=go2_description "${RVIZ_ARG}" > "${STACK_LOG}" 2>&1 &
      STACK_PID=$!
      STACK_STARTED=1
      WAIT_ITERS=900
    fi
    READY=0
    for _ in $(seq 1 "${WAIT_ITERS}"); do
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
  # Prefer launching the actual Windows python.exe directly as a WSL interop child:
  # then $BRIDGE_PID is the real Python bridge and can be killed reliably.  Launching
  # via PowerShell creates a Python grandchild that may outlive a terminated PowerShell.
  WIN_PY="${PS5_WINDOWS_PYTHON:-}"
  if [ -z "${WIN_PY}" ] && [ -n "${POWERSHELL}" ] && [ -x "${POWERSHELL}" ]; then
    WIN_PY_WIN="$("${POWERSHELL}" -NoProfile -Command '(Get-Command python).Source' 2>/dev/null | tr -d '\r' | head -1)"
    if [ -n "${WIN_PY_WIN}" ]; then
      WIN_PY="$(wslpath -u "${WIN_PY_WIN}" 2>/dev/null || true)"
    fi
  fi
  BRIDGE_ARGS=(--port "${PORT}")
  [ -n "${WSL_IP}" ] && BRIDGE_ARGS+=(--host "${WSL_IP}")
  if [ -n "${WIN_BRIDGE}" ] && [ -n "${WIN_PY}" ] && [ -x "${WIN_PY}" ]; then
    echo "==> Starting Windows DualSense HID bridge -> UDP ${PORT} (WSL IP ${WSL_IP:-auto})"
    "${WIN_PY}" "${SCRIPT_DIR}/ps5_bridge_windows.py" "${BRIDGE_ARGS[@]}" > "${BRIDGE_LOG}" 2>&1 &
    BRIDGE_PID=$!
    BRIDGE_STARTED=1
    sleep 1.5
    if kill -0 "${BRIDGE_PID}" 2>/dev/null; then
      echo "    Windows bridge started (log: ${BRIDGE_LOG})"
    else
      echo "    WARN: Windows bridge exited (Python/controller missing?); see ${BRIDGE_LOG}" >&2
      tail -5 "${BRIDGE_LOG}" >&2 || true
      BRIDGE_PID=""
    fi
  elif [ -n "${WIN_BRIDGE}" ] && [ -n "${POWERSHELL}" ] && [ -x "${POWERSHELL}" ]; then
    # Fallback: PowerShell -> Windows python (still works; cleanup also queries Win32_Process).
    HOST_ARGS=""
    [ -n "${WSL_IP}" ] && HOST_ARGS="--host ${WSL_IP}"
    echo "==> Starting Windows DualSense HID bridge via PowerShell -> UDP ${PORT} (WSL IP ${WSL_IP:-auto})"
    # shellcheck disable=SC2086
    "${POWERSHELL}" -NoProfile -Command "& python '${WIN_BRIDGE}' --port ${PORT} ${HOST_ARGS}" \
      > "${BRIDGE_LOG}" 2>&1 &
    BRIDGE_PID=$!
    BRIDGE_STARTED=1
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
echo "             L2+X=StandUp in PASSIVE/FIXEDDOWN, FIXEDDOWN(down) in RL (state-aware);"
echo "             L2+O=PASSIVE, L2+Square=FIXEDDOWN, L2+Triangle=cancel"
echo "    node log: ${NODE_LOG} | bridge log: ${BRIDGE_LOG}"
NODE_STARTED=1
set +e
bash "${SCRIPT_DIR}/run_ps5_control.sh" "${NODE_ARGS[@]}" 2>&1 | tee "${NODE_LOG}"
NODE_RC=${PIPESTATUS[0]}
set -e
echo "==> PS5 node exited (rc=${NODE_RC})"
exit "${NODE_RC}"
