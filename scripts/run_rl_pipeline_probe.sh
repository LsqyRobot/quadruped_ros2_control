#!/usr/bin/env bash
# v0.0.3: drive rl_quadruped_controller into RL and capture observation/inference
# pipeline statistics (500 Hz updates, ~50 Hz sampled/inference, 100-frame queues).
# Artifacts: build/rl_pipeline_probe/{mujoco,control}.log
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

export ROS_DOMAIN_ID="${QUADRUPED_RL_PROBE_ROS_DOMAIN_ID:-43}"
exec python3 "${REPO_ROOT}/scripts/tools/rl_pipeline_probe.py" "$@"
