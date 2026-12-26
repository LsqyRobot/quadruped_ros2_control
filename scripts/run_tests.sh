#!/usr/bin/env bash
# Full v0.0.3 test suite (static/config tests + live MuJoCo 4.2.0 integration).
#
# Requirements:
#   * scripts/setup_env.sh has installed the external dependencies
#   * scripts/build.sh has built the ROS2 workspace
#   * WSLg (DISPLAY) is available; no other unitree_mujoco is running
#
# The suite starts its own MuJoCo/ROS2 stack once and stops it afterwards.
# ROS2 uses domain 43 by default so it does not clash with a manual session
# (override with QUADRUPED_TEST_ROS_DOMAIN_ID). Unitree DDS stays on domain 1.
#
#   bash scripts/run_tests.sh                       # everything
#   bash scripts/run_tests.sh -m "not integration"  # fast static tests only
#   bash scripts/run_tests.sh -k trotting -vv       # subset
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

export ROS_DOMAIN_ID="${QUADRUPED_TEST_ROS_DOMAIN_ID:-43}"
export PYTHONUNBUFFERED=1
cd "${REPO_ROOT}"

echo "==> v0.0.3 test suite (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, Unitree DDS domain=1)"
echo "==> Logs/artifacts: ${REPO_ROOT}/build/test_v003/"
exec python3 -m pytest -v "$@"
