#!/usr/bin/env bash
# Bootstrap Conan 2 and materialize the v0.0.2 external native dependency
# environment (mujoco/4.2.0 + unitree_sdk2/2.0.0+be1afa8) under build/conan.
#
# Usage (from anywhere):
#   bash scripts/conan_install.sh
#   CONAN_RELOCK=1 bash scripts/conan_install.sh      # after editing recipes
#   QUADRUPED_CONAN_MUJOCO_TARBALL=/path/mujoco-4.2.0-linux-x86_64.tar.gz \
#   QUADRUPED_CONAN_UNITREE_SDK2_TARBALL=/path/unitree_sdk2-be1afa8.tar.gz \
#       bash scripts/conan_install.sh                  # offline; sha256 still checked
#
# Requirements: Ubuntu 22.04 x86_64, python3.10-venv, network access to GitHub
# unless both local tarballs are provided. This script never writes /opt and
# never runs ldconfig.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

VENV="${QUADRUPED_CONAN_VENV:-${HOME}/.local/venvs/conan}"
CONAN_VERSION="${QUADRUPED_CONAN_VERSION:-2.36.0}"
PROFILE="${QUADRUPED_CONAN_PROFILE:-${REPO_ROOT}/conan/profiles/linux-x86_64-gcc11}"
OUT="${QUADRUPED_CONAN_OUT:-${REPO_ROOT}/build/conan}"
LOCKFILE="${REPO_ROOT}/conan/conan.lock"

if [ "$(uname -s)" != "Linux" ] || [ "$(uname -m)" != "x86_64" ]; then
  echo "conan_install.sh: only Linux x86_64 is supported by these binary recipes" >&2
  exit 1
fi
if [ ! -f "${PROFILE}" ]; then
  echo "conan_install.sh: profile not found: ${PROFILE}" >&2
  exit 1
fi

echo "==> Conan 2 virtualenv: ${VENV}"
if [ ! -x "${VENV}/bin/conan" ]; then
  if ! python3 -m venv --help >/dev/null 2>&1; then
    echo "error: the Python venv module is missing. Install it first:" >&2
    echo "       sudo apt-get update && sudo apt-get install -y python3.10-venv" >&2
    exit 1
  fi
  mkdir -p "$(dirname -- "${VENV}")"
  python3 -m venv "${VENV}"
  "${VENV}/bin/python" -m pip install --quiet --upgrade pip
  "${VENV}/bin/python" -m pip install --quiet "conan==${CONAN_VERSION}"
fi
CONAN="${VENV}/bin/conan"
echo "    $("${CONAN}" --version)"

PROFILE_ARGS=(-pr:h "${PROFILE}" -pr:b "${PROFILE}")

echo "==> [1/3] conan create mujoco/4.2.0 (official Linux x86_64 release tarball)"
"${CONAN}" create "${REPO_ROOT}/conan/recipes/mujoco/4.2.0" \
  "${PROFILE_ARGS[@]}" --build=missing --no-remote

echo "==> [1/3] conan create unitree_sdk2/2.0.0+be1afa8 (pinned commit be1afa8)"
"${CONAN}" create "${REPO_ROOT}/conan/recipes/unitree_sdk2/2.0.0+be1afa8" \
  "${PROFILE_ARGS[@]}" --build=missing --no-remote

if [ "${CONAN_RELOCK:-0}" = "1" ] || [ ! -f "${LOCKFILE}" ]; then
  echo "==> [2/3] conan lock create -> ${LOCKFILE}"
  "${CONAN}" lock create "${REPO_ROOT}/conan" "${PROFILE_ARGS[@]}" \
    --lockfile-out="${LOCKFILE}" --no-remote
else
  echo "==> [2/3] using committed lockfile: ${LOCKFILE} (CONAN_RELOCK=1 to regenerate)"
fi

echo "==> [3/3] conan install consumer -> ${OUT}"
if ! "${CONAN}" install "${REPO_ROOT}/conan" --output-folder="${OUT}" "${PROFILE_ARGS[@]}" \
    --lockfile="${LOCKFILE}" --build=missing --no-remote; then
  echo "error: conan install failed. If recipes changed, regenerate the lock and retry:" >&2
  echo "       CONAN_RELOCK=1 bash ${SCRIPT_DIR}/conan_install.sh" >&2
  exit 1
fi

for generated in conan_toolchain.cmake mujoco-config.cmake unitree_sdk2-config.cmake conanrun.sh; do
  if [ ! -f "${OUT}/${generated}" ]; then
    echo "error: expected generator output is missing: ${OUT}/${generated}" >&2
    exit 1
  fi
done

echo
echo "==> Conan environment ready in ${OUT}"
echo "    CMake consumer:  cmake -S conan/verify -B build/conan_verify \\"
echo "                       -DCMAKE_TOOLCHAIN_FILE=${OUT}/conan_toolchain.cmake -DCMAKE_BUILD_TYPE=Release"
echo "    Verify:          bash ${SCRIPT_DIR}/conan_verify.sh"
echo "    ROS runtime:     source scripts/env.sh   # auto-loads Conan runtime (conan_env.sh is optional)"
echo "    colcon (fresh):  bash ${SCRIPT_DIR}/conan_colcon.sh"
