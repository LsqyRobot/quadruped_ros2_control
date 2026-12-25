#!/usr/bin/env bash
# Install the external dependencies required by the v0.0.1 MuJoCo stack:
#   * ROS2 Humble packages used by the Go2 MuJoCo demo
#   * unitree_sdk2  -> /opt/unitree_robotics
#   * MuJoCo 3.3.3  -> /opt/mujoco
#   * unitree_mujoco -> ~/quadruped_deps/unitree_mujoco (built in simulate/build)
#
# Tested on WSL2 Ubuntu 22.04 with ROS2 Humble already installed.
# Re-running is safe: existing installs and sources are reused.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

DEPS_ROOT="${QUADRUPED_DEPS_ROOT:-${HOME}/quadruped_deps}"
SDK2_DIR="${DEPS_ROOT}/unitree_sdk2"
MUJOCO_DIR="${DEPS_ROOT}/unitree_mujoco"
SDK2_PREFIX="${UNITREE_SDK2_PREFIX:-/opt/unitree_robotics}"
MUJOCO_PREFIX="${MUJOCO_PREFIX:-/opt/mujoco}"

SDK2_URL="https://github.com/unitreerobotics/unitree_sdk2.git"
SDK2_COMMIT="be1afa825809fab7b0f1ebd42db6c25a6e080cdb"
MUJOCO_URL_REPO="https://github.com/legubiao/unitree_mujoco.git"
MUJOCO_COMMIT="ace942311ffef188d6ce15fc6728a1aafceeba63"
MUJOCO_VERSION="3.3.3"
MUJOCO_TARBALL="mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz"
MUJOCO_URL="https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/${MUJOCO_TARBALL}"
MUJOCO_SHA256="f67f69f74bd05b6ae93c12847bb85d2d84f7eae23d228b9d127df5bb9ea5743a"

say() { printf '\n==> %s\n' "$*"; }
die() { printf '\nERROR: %s\n' "$*" >&2; exit 1; }

if [ ! -f /opt/ros/humble/setup.bash ]; then
  die "ROS2 Humble was not found at /opt/ros/humble. Install ROS2 Humble first (see README.md), then rerun this script."
fi
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
    echo "WARNING: v0.0.1 was verified on Ubuntu 22.04 (jammy); detected: ${PRETTY_NAME:-unknown}" >&2
  fi
fi

if [ "$(id -u)" -eq 0 ]; then
  SUDO=""
else
  command -v sudo >/dev/null 2>&1 || die "sudo is required to install packages and files under /opt."
  SUDO="sudo"
fi

if [ -z "${SUDO}" ] || sudo -n true 2>/dev/null; then
  :
else
  echo "sudo may ask for your password for package installation and /opt writes."
fi

# ---------------------------------------------------------------------------
# 1. System and ROS2 packages
# ---------------------------------------------------------------------------
say "Installing ROS2 Humble and C++ build dependencies"
${SUDO} apt-get update
${SUDO} apt-get install -y \
  ca-certificates curl git build-essential cmake pkg-config \
  libeigen3-dev libyaml-cpp-dev libboost-program-options-dev libfmt-dev \
  libglfw3-dev libx11-dev libxrandr-dev libxext-dev \
  libxinerama-dev libxcursor-dev libxi-dev \
  ros-humble-ros2-control \
  ros-humble-ros2controlcli \
  ros-humble-controller-manager \
  ros-humble-joint-state-broadcaster \
  ros-humble-imu-sensor-broadcaster \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-rviz2

# ---------------------------------------------------------------------------
# 2. Source repositories (pinned commits)
# ---------------------------------------------------------------------------
mkdir -p "${DEPS_ROOT}"

clone_pinned() {
  local dir="$1" url="$2" commit="$3" name="$4"
  if [ ! -d "${dir}/.git" ]; then
    say "Cloning ${name} into ${dir}"
    git clone "${url}" "${dir}"
  fi
  local actual
  actual="$(git -C "${dir}" rev-parse HEAD)"
  if [ "${actual}" != "${commit}" ]; then
    say "Checking out ${name} ${commit}"
    git -C "${dir}" fetch --depth 1 origin "${commit}" || true
    git -C "${dir}" checkout --detach "${commit}"
  else
    echo "    ${name} already at ${commit}"
  fi
}

clone_pinned "${SDK2_DIR}" "${SDK2_URL}" "${SDK2_COMMIT}" "unitree_sdk2"
clone_pinned "${MUJOCO_DIR}" "${MUJOCO_URL_REPO}" "${MUJOCO_COMMIT}" "unitree_mujoco"

# unitree_mujoco at the pinned commit targets an older MuJoCo API. MuJoCo
# 3.3.3 renamed mjDSBL_ISLAND to mjENBL_ISLAND, so apply the small source
# compatibility patch kept in this repository before building.
MUJOCO_PATCH="${REPO_ROOT}/scripts/patches/unitree_mujoco_mujoco_3.3.3.patch"
if [ -f "${MUJOCO_PATCH}" ]; then
  if git -C "${MUJOCO_DIR}" apply --reverse --check "${MUJOCO_PATCH}" 2>/dev/null; then
    echo "    unitree_mujoco MuJoCo ${MUJOCO_VERSION} compatibility patch already applied"
  elif git -C "${MUJOCO_DIR}" apply --check "${MUJOCO_PATCH}" 2>/dev/null; then
    git -C "${MUJOCO_DIR}" apply "${MUJOCO_PATCH}"
    echo "    Applied unitree_mujoco MuJoCo ${MUJOCO_VERSION} compatibility patch"
  else
    echo "WARNING: could not apply ${MUJOCO_PATCH}; refusing to silently build a possibly broken tree." >&2
    exit 1
  fi
fi

# ---------------------------------------------------------------------------
# 3. unitree_sdk2 -> /opt/unitree_robotics
# ---------------------------------------------------------------------------
SDK2_CONFIG="${SDK2_PREFIX}/lib/cmake/unitree_sdk2/unitree_sdk2Config.cmake"
SDK2_MARKER="${SDK2_PREFIX}/.quadruped_ros2_control_sdk2_commit"

if [ ! -f "${SDK2_CONFIG}" ] \
  || [ "$(cat "${SDK2_MARKER}" 2>/dev/null || true)" != "${SDK2_COMMIT}" ] \
  || [ "${FORCE_REBUILD:-0}" = "1" ]; then
  say "Building and installing unitree_sdk2 -> ${SDK2_PREFIX}"
  cmake -S "${SDK2_DIR}" -B "${SDK2_DIR}/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_EXAMPLES=OFF \
    -DCMAKE_INSTALL_PREFIX="${SDK2_PREFIX}"
  cmake --build "${SDK2_DIR}/build" -j"$(nproc)"
  ${SUDO} cmake --install "${SDK2_DIR}/build"
  printf '%s\n' "${SDK2_COMMIT}" | ${SUDO} tee "${SDK2_MARKER}" >/dev/null
else
  echo "    unitree_sdk2 already installed at ${SDK2_PREFIX}"
fi

# ---------------------------------------------------------------------------
# 4. MuJoCo C++ SDK -> /opt/mujoco
# ---------------------------------------------------------------------------
MUJOCO_CONFIG="${MUJOCO_PREFIX}/lib/cmake/mujoco/mujocoConfig.cmake"
if [ ! -f "${MUJOCO_CONFIG}" ] || [ "${FORCE_REBUILD:-0}" = "1" ]; then
  say "Downloading MuJoCo ${MUJOCO_VERSION} -> ${MUJOCO_PREFIX}"
  _tmp="$(mktemp -d)"
  trap 'rm -rf "${_tmp}"' EXIT
  curl -fL --retry 3 --retry-delay 2 -o "${_tmp}/${MUJOCO_TARBALL}" "${MUJOCO_URL}"
  printf '%s  %s\n' "${MUJOCO_SHA256}" "${_tmp}/${MUJOCO_TARBALL}" | sha256sum -c -
  ${SUDO} mkdir -p "${MUJOCO_PREFIX}"
  ${SUDO} tar -xzf "${_tmp}/${MUJOCO_TARBALL}" --strip-components=1 -C "${MUJOCO_PREFIX}"
  rm -rf "${_tmp}"
  trap - EXIT
else
  echo "    MuJoCo already installed at ${MUJOCO_PREFIX}"
fi

# The official MuJoCo 3.3.3 binary tarball has no CMake package config files,
# while unitree_mujoco's CMakeLists uses find_package(mujoco REQUIRED). Install
# the small config package derived from MuJoCo 3.3.3's own CMakeLists (kept in
# scripts/patches/mujoco-3.3.3-cmake) so both the simulator and future targets
# can find mujoco::mujoco with CMAKE_PREFIX_PATH=/opt/mujoco.
MUJOCO_CMAKE_FILES="${REPO_ROOT}/scripts/patches/mujoco-3.3.3-cmake"
if [ -d "${MUJOCO_CMAKE_FILES}" ]; then
  ${SUDO} mkdir -p "${MUJOCO_PREFIX}/lib/cmake/mujoco"
  ${SUDO} cp -f "${MUJOCO_CMAKE_FILES}"/*.cmake "${MUJOCO_PREFIX}/lib/cmake/mujoco/"
  echo "    Installed MuJoCo CMake package files in ${MUJOCO_PREFIX}/lib/cmake/mujoco"
fi

# Make the SDK/DDS and MuJoCo shared libraries resolvable for ROS2 plugins
# launched outside these helper scripts as well.
_ldconf="$(mktemp)"
for _libdir in "${SDK2_PREFIX}/lib" "${MUJOCO_PREFIX}/lib"; do
  if [ -d "${_libdir}" ]; then
    printf '%s\n' "${_libdir}" >> "${_ldconf}"
  fi
done
${SUDO} install -m 0644 "${_ldconf}" /etc/ld.so.conf.d/00-quadruped_ros2_control.conf
rm -f "${_ldconf}"
${SUDO} ldconfig

# ---------------------------------------------------------------------------
# 5. unitree_mujoco simulator
# ---------------------------------------------------------------------------
SIM_DIR="${MUJOCO_DIR}/simulate"
SIM_BIN="${SIM_DIR}/build/unitree_mujoco"
SIM_MARKER="${SIM_DIR}/build/.quadruped_ros2_control_commit"
SIM_PATCH_HASH="none"
if [ -f "${MUJOCO_PATCH}" ]; then
  SIM_PATCH_HASH="$(sha256sum "${MUJOCO_PATCH}" | cut -d' ' -f1)"
fi
SIM_ID="${MUJOCO_COMMIT}:${SIM_PATCH_HASH}"

if [ ! -x "${SIM_BIN}" ] \
  || [ "$(cat "${SIM_MARKER}" 2>/dev/null || true)" != "${SIM_ID}" ] \
  || [ "${FORCE_REBUILD:-0}" = "1" ]; then
  say "Building unitree_mujoco (commit ${MUJOCO_COMMIT})"
  cmake -S "${SIM_DIR}" -B "${SIM_DIR}/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="${MUJOCO_PREFIX};${SDK2_PREFIX}"
  cmake --build "${SIM_DIR}/build" --target unitree_mujoco -j"$(nproc)"
  printf '%s\n' "${SIM_ID}" > "${SIM_MARKER}"
else
  echo "    unitree_mujoco already built at ${SIM_BIN}"
fi

if ldd "${SIM_BIN}" | grep -q "not found"; then
  echo "ERROR: unitree_mujoco has unresolved shared libraries:" >&2
  ldd "${SIM_BIN}" | grep "not found" >&2
  exit 1
fi

# Go2 over loopback/DDS domain 1, matching xacro/ros2_control.xacro defaults.
SIM_CONFIG="${SIM_DIR}/config.yaml"
if [ -f "${SIM_CONFIG}" ]; then
  say "Configuring ${SIM_CONFIG} for Go2 (lo, domain_id=1, no joystick)"
  python3 - "${SIM_CONFIG}" <<'PY'
import re
import sys

path = sys.argv[1]
text = open(path, "r", encoding="utf-8").read()
values = {
    "robot": 'robot: "go2"  # Robot: go2 (v0.0.1 MuJoCo default)',
    "robot_scene": 'robot_scene: "scene.xml"  # Go2 scene under unitree_robots/go2/',
    "domain_id": 'domain_id: 1  # Unitree DDS domain; must match hardware_unitree_sdk2 <param name="domain">',
    "interface": 'interface: "lo"  # Must match hardware_unitree_sdk2 <param name="network_interface">',
    "use_joystick": 'use_joystick: 0  # 0 = no gamepad required',
}
for key, replacement in values.items():
    pattern = rf"(?m)^{re.escape(key)}:.*$"
    if not re.search(pattern, text):
        raise SystemExit(f"config.yaml is missing the '{key}' key: {path}")
    text = re.sub(pattern, replacement, text)
open(path, "w", encoding="utf-8").write(text)
PY
else
  echo "WARNING: ${SIM_CONFIG} not found; run_mujoco.sh passes -r go2 -n lo -i 1 explicitly." >&2
fi

say "Environment setup complete"
cat <<EOF

Installed:
  unitree_sdk2  ${SDK2_COMMIT:0:12} -> ${SDK2_PREFIX}
  MuJoCo        ${MUJOCO_VERSION} -> ${MUJOCO_PREFIX}
  unitree_mujoco ${MUJOCO_COMMIT:0:12} -> ${MUJOCO_DIR}

Next steps:
  1) bash ${REPO_ROOT}/scripts/build.sh
  2) Terminal A: bash ${REPO_ROOT}/scripts/run_mujoco.sh
     Terminal B: bash ${REPO_ROOT}/scripts/run_control.sh use_rviz:=false
     Terminal C: bash ${REPO_ROOT}/scripts/run_keyboard.sh
EOF
