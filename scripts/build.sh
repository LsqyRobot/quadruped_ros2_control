#!/usr/bin/env bash
# Build the v0.0.3 MuJoCo/ROS2 stack (guide + bringup + RL/inference) for ROS2 Humble.
#
# External native dependencies (MuJoCo 4.2.0 + unitree_sdk2 + bundled
# CycloneDDS) come from the Conan environment generated into build/conan by
# scripts/setup_env.sh / scripts/conan_install.sh. ROS2 packages are still built
# by colcon/ament.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

# shellcheck source=env.sh
source "${SCRIPT_DIR}/env.sh"

cd "${REPO_ROOT}"

TOOLCHAIN="${REPO_ROOT}/build/conan/conan_toolchain.cmake"
if [ ! -f "${TOOLCHAIN}" ]; then
  echo "Conan toolchain not found: ${TOOLCHAIN}" >&2
  echo "Run: bash ${SCRIPT_DIR}/setup_env.sh" >&2
  exit 1
fi

# A build tree created by the v0.0.1 /opt flow must not be reused with a
# different toolchain. Detect it before colcon silently mixes caches.
CACHE="${REPO_ROOT}/build/hardware_unitree_sdk2/CMakeCache.txt"
if [ -f "${CACHE}" ]; then
  CACHED_TOOLCHAIN="$(sed -n 's/^CMAKE_TOOLCHAIN_FILE:FILEPATH=//p' "${CACHE}" | head -n 1 || true)"
  if [ "${CACHED_TOOLCHAIN}" != "${TOOLCHAIN}" ]; then
    echo "ERROR: existing build cache was not created with the v0.0.2 Conan toolchain." >&2
    echo "       (cached CMAKE_TOOLCHAIN_FILE='${CACHED_TOOLCHAIN}')" >&2
    echo "       Remove old v0.0.1 build artifacts and reinstall dependencies:" >&2
    echo "         cd ${REPO_ROOT}" >&2
    echo "         rm -rf build install log" >&2
    echo "         bash scripts/setup_env.sh" >&2
    echo "         bash scripts/build.sh" >&2
    exit 1
  fi
fi

echo "==> Building ROS2 Humble MuJoCo/Webots core stack in ${REPO_ROOT}"
echo "    ROS_DISTRO=${ROS_DISTRO:-<unset>} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset>}"
echo "    Conan toolchain: ${TOOLCHAIN}"

colcon build \
  --symlink-install \
  --packages-up-to \
    unitree_guide_controller \
    hardware_unitree_sdk2 \
    webots_quadruped_hardware \
    keyboard_input \
    go2_description \
    g1_description \
    quadruped_bringup \
    rl_quadruped_controller \
    rl_inference \
    rqt_rl_fsm_control \
  --cmake-args \
    -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON

echo
echo "==> Build complete. Activate the workspace in a new terminal with:"
echo "    source ${REPO_ROOT}/scripts/env.sh"
echo "    bash ${REPO_ROOT}/scripts/run_mujoco.sh"
