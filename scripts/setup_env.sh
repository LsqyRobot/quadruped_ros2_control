#!/usr/bin/env bash
# v0.0.2 external dependency setup for WSL2 Ubuntu 22.04 + ROS2 Humble.
#
# What this script does:
#   1. installs the ROS2 Humble packages and OS build dependencies used by the
#      Go2 MuJoCo demo (apt / colcon remain the ROS2 package managers);
#   2. clones and pins unitree_sdk2 and unitree_mujoco;
#   3. applies the MuJoCo 4.2.0 compatibility patch to unitree_mujoco;
#   4. installs Conan 2 in a user virtualenv and materializes the pinned
#      external native dependencies (mujoco/4.2.0, unitree_sdk2/2.0.0+be1afa8
#      plus its bundled CycloneDDS) in the Conan cache, generating
#      build/conan/{conan_toolchain.cmake,conanrun.sh,*-config.cmake};
#   5. builds unitree_mujoco against the Conan-provided MuJoCo 4.2.0;
#   6. configures the simulator for Go2 on loopback / Unitree DDS domain 1.
#
# Re-running is safe. This script does NOT write /opt or run ldconfig; all
# native dependency resolution is per-user through Conan and explained in
# conan/README.md.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

DEPS_ROOT="${QUADRUPED_DEPS_ROOT:-${HOME}/quadruped_deps}"
SDK2_DIR="${DEPS_ROOT}/unitree_sdk2"
MUJOCO_DIR="${DEPS_ROOT}/unitree_mujoco"

SDK2_URL="https://github.com/unitreerobotics/unitree_sdk2.git"
SDK2_COMMIT="be1afa825809fab7b0f1ebd42db6c25a6e080cdb"
MUJOCO_URL_REPO="https://github.com/legubiao/unitree_mujoco.git"
MUJOCO_COMMIT="ace942311ffef188d6ce15fc6728a1aafceeba63"
MUJOCO_VERSION="4.2.0"
MUJOCO_PATCH="${REPO_ROOT}/scripts/patches/unitree_mujoco_mujoco_4.2.0.patch"
BRIDGE_PATCH="${REPO_ROOT}/scripts/patches/unitree_mujoco_bridge_rate.patch"
TOOLCHAIN="${REPO_ROOT}/build/conan/conan_toolchain.cmake"

say() { printf '\n==> %s\n' "$*"; }
die() { printf '\nERROR: %s\n' "$*" >&2; exit 1; }

if [ ! -f /opt/ros/humble/setup.bash ]; then
  die "ROS2 Humble was not found at /opt/ros/humble. Install ROS2 Humble first (see README.md), then rerun this script."
fi
if [ -r /etc/os-release ]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  if [ "${VERSION_CODENAME:-}" != "jammy" ]; then
    echo "WARNING: v0.0.2 was verified on Ubuntu 22.04 (jammy); detected: ${PRETTY_NAME:-unknown}" >&2
  fi
fi

if [ "$(id -u)" -eq 0 ]; then
  SUDO=""
else
  command -v sudo >/dev/null 2>&1 || die "sudo is required to install packages."
  SUDO="sudo"
fi

# ---------------------------------------------------------------------------
# 1. System and ROS2 packages (ROS2 side stays apt + colcon)
# ---------------------------------------------------------------------------
say "Installing ROS2 Humble and C++ build dependencies"
${SUDO} apt-get update
${SUDO} apt-get install -y \
  ca-certificates curl git build-essential cmake pkg-config binutils \
  python3-venv python3-pytest \
  libeigen3-dev libyaml-cpp-dev libboost-program-options-dev libfmt-dev \
  libglfw3-dev libx11-dev libxrandr-dev libxext-dev \
  libxinerama-dev libxcursor-dev libxi-dev \
  ros-humble-ros2-control \
  ros-humble-ros2controlcli \
  ros-humble-controller-manager \
  ros-humble-joint-state-broadcaster \
  ros-humble-imu-sensor-broadcaster \
  ros-humble-webots-ros2-control \
  ros-humble-webots-ros2-driver \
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

# MuJoCo 4.2.0 changed the simulate.cc API. The v0.0.1 3.3.3 patch is
# incompatible; restore the two tracked files before applying the 4.2.0 patch.
if [ ! -f "${MUJOCO_PATCH}" ]; then
  die "missing MuJoCo 4.2.0 compatibility patch: ${MUJOCO_PATCH}"
fi
if git -C "${MUJOCO_DIR}" apply --reverse --check "${MUJOCO_PATCH}" 2>/dev/null; then
  echo "    unitree_mujoco MuJoCo ${MUJOCO_VERSION} compatibility patch already applied"
else
  git -C "${MUJOCO_DIR}" checkout -- simulate/src/mujoco/simulate.cc simulate/src/mujoco/simulate.h
  if ! git -C "${MUJOCO_DIR}" apply --check "${MUJOCO_PATCH}"; then
    die "could not apply ${MUJOCO_PATCH} to ${MUJOCO_DIR}"
  fi
  git -C "${MUJOCO_DIR}" apply "${MUJOCO_PATCH}"
  echo "    Applied unitree_mujoco MuJoCo ${MUJOCO_VERSION} compatibility patch"
fi

# v0.0.3: make the LowState/IMU DDS bridge rate configurable. The v0.0.2 bridge
# hard-coded a 1 ms (1000 Hz) RecurrentThread; default is now 500 Hz, matching
# the Go2 physics step and controller_manager.update_rate.
if [ ! -f "${BRIDGE_PATCH}" ]; then
  die "missing unitree_mujoco bridge-rate patch: ${BRIDGE_PATCH}"
fi
if git -C "${MUJOCO_DIR}" apply --reverse --check "${BRIDGE_PATCH}" 2>/dev/null; then
  echo "    unitree_mujoco bridge-rate patch already applied"
else
  if ! git -C "${MUJOCO_DIR}" apply --check "${BRIDGE_PATCH}"; then
    die "could not apply ${BRIDGE_PATCH} to ${MUJOCO_DIR}"
  fi
  git -C "${MUJOCO_DIR}" apply "${BRIDGE_PATCH}"
  echo "    Applied unitree_mujoco bridge-rate patch"
fi

# ---------------------------------------------------------------------------
# 3. Conan 2: native external dependencies in the per-user Conan cache
# ---------------------------------------------------------------------------
say "Installing Conan 2 and external dependencies (MuJoCo ${MUJOCO_VERSION} + unitree_sdk2)"
bash "${SCRIPT_DIR}/conan_install.sh"

# ---------------------------------------------------------------------------
# 4. unitree_mujoco built against the Conan MuJoCo 4.2.0 package
# ---------------------------------------------------------------------------
SIM_DIR="${MUJOCO_DIR}/simulate"
SIM_BIN="${SIM_DIR}/build/unitree_mujoco"
SIM_MARKER="${SIM_DIR}/build/.quadruped_v003_unitree_mujoco"
MUJOCO_PATCH_SHA="$(sha256sum "${MUJOCO_PATCH}" | awk '{print $1}')"
BRIDGE_PATCH_SHA="$(sha256sum "${BRIDGE_PATCH}" | awk '{print $1}')"
SIM_ID="v0.0.3:${MUJOCO_VERSION}:${MUJOCO_COMMIT}:${MUJOCO_PATCH_SHA}:${BRIDGE_PATCH_SHA}:conan"

SIM_NEEDS_BUILD=0
if [ ! -x "${SIM_BIN}" ] || [ "${FORCE_REBUILD:-0}" = "1" ]; then
  SIM_NEEDS_BUILD=1
elif [ "$(cat "${SIM_MARKER}" 2>/dev/null || true)" != "${SIM_ID}" ]; then
  SIM_NEEDS_BUILD=1
elif [ -f "${SIM_DIR}/build/CMakeCache.txt" ]; then
  CACHED_TC="$(sed -n 's/^CMAKE_TOOLCHAIN_FILE:FILEPATH=//p' "${SIM_DIR}/build/CMakeCache.txt" | head -n 1 || true)"
  if [ "${CACHED_TC}" != "${TOOLCHAIN}" ]; then
    SIM_NEEDS_BUILD=1
  fi
fi

if [ "${SIM_NEEDS_BUILD}" = "1" ] && [ -f "${SIM_DIR}/build/CMakeCache.txt" ]; then
  CACHED_TC="$(sed -n 's/^CMAKE_TOOLCHAIN_FILE:FILEPATH=//p' "${SIM_DIR}/build/CMakeCache.txt" | head -n 1 || true)"
  if [ "${CACHED_TC}" != "${TOOLCHAIN}" ]; then
    echo "    Removing legacy unitree_mujoco build cache (cold toolchain)"
    rm -rf "${SIM_DIR}/build"
  fi
fi

if [ "${SIM_NEEDS_BUILD}" = "1" ]; then
  say "Building unitree_mujoco (${MUJOCO_COMMIT}) with MuJoCo ${MUJOCO_VERSION} from Conan"
  cmake -S "${SIM_DIR}" -B "${SIM_DIR}/build" \
    -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN}" \
    -DCMAKE_BUILD_TYPE=Release
  cmake --build "${SIM_DIR}/build" --target unitree_mujoco -j"$(nproc)"
  printf '%s\n' "${SIM_ID}" > "${SIM_MARKER}"
else
  echo "    unitree_mujoco already built at ${SIM_BIN}"
fi

# Verify runtime resolution using the same Conan run environment as env.sh.
set +u
# shellcheck disable=SC1091
source "${REPO_ROOT}/build/conan/conanrun.sh"
set -u
if ldd "${SIM_BIN}" | grep -q 'not found'; then
  echo "ERROR: unitree_mujoco has unresolved shared libraries:" >&2
  ldd "${SIM_BIN}" | grep 'not found' >&2
  exit 1
fi
if ! ldd "${SIM_BIN}" | grep -q 'libmujoco.so.4.2.0'; then
  echo "ERROR: unitree_mujoco is not linked against libmujoco.so.4.2.0:" >&2
  ldd "${SIM_BIN}" | grep -E 'mujoco|ddsc' >&2 || true
  exit 1
fi
if ldd "${SIM_BIN}" | grep -Eq 'libmujoco.*(/opt/|/usr/local/)'; then
  echo "ERROR: unitree_mujoco resolved MuJoCo from /opt or /usr/local instead of Conan:" >&2
  ldd "${SIM_BIN}" | grep 'libmujoco' >&2
  exit 1
fi
if ldd "${SIM_BIN}" | grep -Eq 'lib(ddsc|ddscxx).*(/opt/|/usr/local/)'; then
  echo "ERROR: unitree_mujoco resolved CycloneDDS from /opt or /usr/local instead of Conan:" >&2
  ldd "${SIM_BIN}" | grep -E 'libddsc' >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# 5. Go2 over loopback / Unitree DDS domain 1, matching the xacro defaults
# ---------------------------------------------------------------------------
SIM_CONFIG="${SIM_DIR}/config.yaml"
if [ -f "${SIM_CONFIG}" ]; then
  say "Configuring ${SIM_CONFIG} for Go2 (lo, domain_id=1, no joystick)"
  python3 - "${SIM_CONFIG}" <<'PY'
import re
import sys

path = sys.argv[1]
text = open(path, "r", encoding="utf-8").read()
values = {
    "robot": 'robot: "go2"  # Robot: go2 (v0.0.2 MuJoCo default)',
    "robot_scene": 'robot_scene: "scene.xml"  # Go2 scene under unitree_robots/go2/',
    "domain_id": 'domain_id: 1  # Unitree DDS domain; must match hardware_unitree_sdk2 <param name="domain">',
    "interface": 'interface: "lo"  # Must match hardware_unitree_sdk2 <param name="network_interface">',
    "use_joystick": 'use_joystick: 0  # 0 = no gamepad required',
    "bridge_rate_hz": 'bridge_rate_hz: 500  # LowState/IMU bridge rate (Hz); keep equal to controller_manager.update_rate',
}
for key, replacement in values.items():
    pattern = rf"(?m)^{re.escape(key)}:.*$"
    if not re.search(pattern, text):
        if key == "bridge_rate_hz":
            text = text.rstrip("\n") + "\n" + replacement + "\n"
            continue
        raise SystemExit(f"config.yaml is missing the '{key}' key: {path}")
    text = re.sub(pattern, replacement, text)
open(path, "w", encoding="utf-8").write(text)
PY
else
  echo "WARNING: ${SIM_CONFIG} not found; run_mujoco.sh passes -r go2 -n lo -i 1 explicitly." >&2
fi

say "Environment setup complete"
cat <<EOF

Installed with Conan (per-user cache, no /opt or ldconfig changes):
  mujoco          ${MUJOCO_VERSION}
  unitree_sdk2    ${SDK2_COMMIT:0:12} (includes bundled CycloneDDS)
  unitree_mujoco  ${MUJOCO_COMMIT:0:12} -> ${MUJOCO_DIR}
  Conan toolchain build/conan/conan_toolchain.cmake

Next steps:
  1) bash ${REPO_ROOT}/scripts/build.sh
  2) # v0.0.3 one-command bringup (starts unitree_mujoco + controller + RViz):
     source ${REPO_ROOT}/scripts/env.sh
     ros2 launch unitree_guide_controller mujoco.launch.py pkg_description:=go2_description
     # RL:   ros2 launch rl_quadruped_controller mujoco.launch.py pkg_description:=go2_description
     # OCS2: ros2 launch ocs2_quadruped_controller mujoco.launch.py pkg_description:=go2_description
     # (already-running simulator: add start_sim:=false; headless: add use_rviz:=false)
     bash ${REPO_ROOT}/scripts/run_keyboard.sh    # optional second terminal for guide teleop
  3) bash ${REPO_ROOT}/scripts/run_tests.sh       # full static + E2E test suite

Optional RL inference runtimes (libtorch, ONNX Runtime, MNN) are discovered under
  ${DEPS_ROOT}/libtorch, ${DEPS_ROOT}/onnxruntime and ${DEPS_ROOT}/mnn.
  If absent, rl_inference still builds but only the found backends are available;
  see libraries/rl_inference/README.md and robot_control.yaml (inference_backend).
EOF
