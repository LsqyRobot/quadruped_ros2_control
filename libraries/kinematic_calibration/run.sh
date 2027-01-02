#!/usr/bin/env bash
# Standalone entry.  All arguments such as --out stay relative to the caller.
set -eo pipefail
src="$(cd "$(dirname "$0")" && pwd)"
work="$(realpath -m "${CALIBRATION_WORK_DIR:-$PWD/build/kinematic_calibration}")"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$work/build:$src/python:${PYTHONPATH:-}"
if [[ $# -eq 0 ]]; then set -- demo; fi
case "$1" in
    -h|--help)
        echo "bash run.sh demo | test | build | inspect MODEL.json | fit CONFIG.json --out DIR | pivot CONFIG.json --out DIR"
        echo "bash run.sh design CONFIG.json --count N --out DIR"
        echo "示例、构建和测试目录 $work"
        exit 0 ;;
esac
mkdir -p "$work"/{tmp,logs}
export TMPDIR="$work/tmp"
if [[ ! -s "$work/build/CMakeCache.txt" ]]; then
    generator=()
    if command -v ninja >/dev/null; then generator=(-G Ninja); fi
    cmake -S "$src" -B "$work/build" "${generator[@]}" -DCMAKE_BUILD_TYPE=Release \
        -DCALIBRATION_PYTHON=ON -DBUILD_TESTING=ON -DCMAKE_INSTALL_PREFIX="$work/install" >&2
fi
cmake --build "$work/build" --parallel "${CALIBRATION_JOBS:-2}" >&2
case "$1" in
    build) cmake --install "$work/build" ;;
    test) ctest --test-dir "$work/build" --output-on-failure ;;
    demo)
        if [[ $# -gt 2 ]]; then echo '用法 demo [新的输出目录]' >&2; exit 2; fi
        demo="${2:-$work/demo/$(date +%Y%m%d-%H%M%S)-$$}"
        if [[ -e "$demo" ]]; then echo "已存在 $demo" >&2; exit 2; fi
        for model in urdf dh mdh; do
            echo "== $model =="
            python3 -m kinematic_calibration fit "$src/examples/fit_$model.json" --out "$demo/$model"
        done
        python3 -m kinematic_calibration pivot "$src/examples/pivot.json" --out "$demo/pivot" ;;
    *) exec python3 -m kinematic_calibration "$@" ;;
esac
