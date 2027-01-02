#!/usr/bin/env bash
# 不启动控制器，不连接硬件。仅 industrial 对照需要现有的 KDL/MuJoCo/OCS2 环境。
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
src="$root/libraries/kinematic_calibration"
lab="${ARM_LAB_DIR:-$root/build/rsi/industrial_arms}"
export CALIBRATION_WORK_DIR="${CALIBRATION_WORK_DIR:-$lab/calibration}"
if [[ "${1:-}" == "industrial" ]]; then
    shift
    if [[ ${1:-} != "exact" && ${1:-} != "screen" && ${1:-} != "confirm" ]]; then
        echo '用法 industrial {exact|screen|confirm} [新的输出目录] [--raw-command]' >&2
        exit 2
    fi
    bash "$src/run.sh" build
    source "$root/scripts/industrial_arm_env.sh"
    work="$(realpath "$CALIBRATION_WORK_DIR")"
    export TMPDIR="$work/tmp" PYTHONPATH="$work/build:$src/python:$PYTHONPATH"
    if ! compgen -G "$ARM_LAB_DIR/build/industrial_arm_native*.so" >/dev/null; then
        echo "缺少工业臂仿真，请先构建 bash scripts/build_industrial_arm.sh" >&2
        exit 2
    fi
    if [[ $# -eq 1 ]]; then set -- "$1" "$work/results/$1-$(date +%Y%m%d-%H%M%S)-$$"; fi
    exec python3 "$src/experiments/industrial.py" "$@"
fi
exec bash "$src/run.sh" "$@"
