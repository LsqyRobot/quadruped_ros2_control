#!/usr/bin/env bash
# WSL side of the PS5 DualSense controller integration.
# Start the Go2 RL stack first (same ROS_DOMAIN_ID, default 0), then run this.
set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"
exec python3 "${SCRIPT_DIR}/tools/ps5_control_node.py" "$@"
