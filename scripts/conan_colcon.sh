#!/usr/bin/env bash
# Optional standalone wrapper: build the v0.0.2 ROS2 MuJoCo core stack with the
# Conan-generated CMake toolchain, while leaving ROS2/ament/colcon and apt dependencies intact.
#
# Verified in an isolated workspace copy: hardware_unitree_sdk2 alone and the
# six-package core closure build successfully with this command.
#
# IMPORTANT: use a clean workspace (fresh copy/checkout), or remove build/ and
# install/ first. A CMake cache created by the legacy /opt-based build cannot be
# switched to the Conan toolchain in place.
#
# Usage: bash scripts/conan_colcon.sh
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
TOOLCHAIN="${REPO_ROOT}/build/conan/conan_toolchain.cmake"

if [ ! -f "${TOOLCHAIN}" ]; then
  echo "conan_colcon.sh: ${TOOLCHAIN} is missing; run scripts/conan_install.sh first" >&2
  exit 1
fi

existing_cache="${REPO_ROOT}/build/hardware_unitree_sdk2/CMakeCache.txt"
if [ -f "${existing_cache}" ]; then
  existing_toolchain="$(sed -n 's/^CMAKE_TOOLCHAIN_FILE:FILEPATH=//p' "${existing_cache}")"
  if [ "${existing_toolchain}" != "${TOOLCHAIN}" ]; then
    echo "conan_colcon.sh: refusing to mix toolchains in an existing build cache." >&2
    echo "  existing CMAKE_TOOLCHAIN_FILE: ${existing_toolchain:-<empty, legacy build>}" >&2
    echo "  wanted:                         ${TOOLCHAIN}" >&2
    echo "  Use a clean checkout/workspace copy, or remove build/ and install/ first." >&2
    exit 1
  fi
fi

if [ -z "${ROS_DISTRO:-}" ]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
fi

cd "${REPO_ROOT}"
echo "==> colcon build with Conan toolchain: ${TOOLCHAIN}"
colcon build \
  --symlink-install \
  --packages-up-to \
    unitree_guide_controller \
    hardware_unitree_sdk2 \
    keyboard_input \
    go2_description \
  --cmake-args \
    -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN}" \
    -DCMAKE_BUILD_TYPE=Release

echo
echo "==> Build finished. Runtime environment (Conan runtime is loaded by env.sh):"
echo "    source ${REPO_ROOT}/scripts/env.sh"
