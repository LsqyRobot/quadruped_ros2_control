#!/usr/bin/env bash
# Start the keyboard teleop node in an interactive terminal.
# The node reads single keys from stdin, so it must stay in the foreground.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

echo "==> Keyboard control"
echo "    1: passive  2: fixed down/stand (press twice, wait ~2 s each time)"
echo "    3: free stand  4: trotting  5: swing test  6: balance test"
echo "    W/S: forward/back  A/D: lateral  J/L: yaw  I/K: height  Space: stop"
exec ros2 run keyboard_input keyboard_input
