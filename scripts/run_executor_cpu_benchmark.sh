#!/usr/bin/env bash
# A/B CPU benchmark for the controller_manager executor choice.
#
# Runs the real Go2 MuJoCo stack (headless ROS2, MuJoCo window still needed for
# WSLg) with the repository-built quadruped_control_node using either the
# single-threaded (v0.0.2 default) or multi-threaded executor. Samples CPU once
# per second during FIXEDSTAND and TROTTING forward phases.
#
#   bash scripts/run_executor_cpu_benchmark.sh
#   bash scripts/run_executor_cpu_benchmark.sh --runs 3
#   bash scripts/run_executor_cpu_benchmark.sh --executors single,multi --runs 3
#
# Logs: build/executor_cpu/{benchmark.log,<executor>_runN.log,summary.md,summary.json}
# ROS domain defaults to 44 (isolated from tests=43 and verify=42); Unitree DDS
# stays on domain 1/lo and no other unitree_mujoco may be running.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

export ROS_DOMAIN_ID="${QUADRUPED_BENCH_ROS_DOMAIN_ID:-44}"
export PYTHONUNBUFFERED=1
cd "${REPO_ROOT}"

echo "==> executor CPU benchmark (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, Unitree DDS domain=1)"
exec python3 "${SCRIPT_DIR}/executor_cpu_benchmark.py" "$@"
