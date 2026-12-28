#!/usr/bin/env bash
# One-command Webots R2025a Go2 RL stack (same rl_quadruped_controller as MuJoCo).
#
#   bash scripts/run_webots.sh                 # show the Webots GUI (default)
#   bash scripts/run_webots.sh --headless      # --no-rendering (smoke/remote use)
#   bash scripts/run_webots.sh --odometer-log  # log GPS odometer at 1 Hz (debug)
#   bash scripts/run_webots.sh mode:=fast      # extra args go to webots.launch.py
#   bash scripts/run_webots.sh use_sim_time:=false   # wall clock instead of Webots /clock
#
# Then in another terminal (same ROS_DOMAIN_ID, default 0):
#   bash scripts/run_rqt_control.sh
#   ros2 action send_goal /rl_quadruped_controller/stand_up \
#     control_input_msgs/action/StandUp "{}" --feedback
#   # or PS5: bash scripts/run_ps5_joystick.sh --webots   (GUI; add --webots-headless for no window)
#
# Under the hood this is:
#   ros2 launch webots_quadruped_hardware webots.launch.py gui:=true ...
# Webots R2025a + webots_ros2_control/driver must be installed (see docs/webots.md).
# Do not run this together with the MuJoCo stack: both default to ROS_DOMAIN_ID=0
# and Webots uses a single-instance port 1234.  Ctrl+C stops the launch; if a
# Webots process lingers, see docs/webots.md for the cleanup commands.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

GUI=1
EXTRA_ARGS=()
usage() {
  awk 'NR==1 {next} /^#/ {sub(/^# ?/, ""); print; next} {exit}' "$0"
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --gui) GUI=1; shift ;;
    --headless) GUI=0; shift ;;
    --odometer-log) EXTRA_ARGS+=('odometer_log:=true'); shift ;;
    -h|--help) usage; exit 0 ;;
    --) shift; EXTRA_ARGS+=("$@"); break ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

if [ "${GUI}" -eq 1 ] && [ -z "${DISPLAY:-}" ]; then
  echo "ERROR: DISPLAY is not set; Webots GUI needs WSLg/X11. Use --headless or set DISPLAY." >&2
  exit 1
fi

echo "==> Starting Webots Go2 RL stack (gui:=${GUI})"
exec ros2 launch webots_quadruped_hardware webots.launch.py "gui:=${GUI}" "${EXTRA_ARGS[@]}"
