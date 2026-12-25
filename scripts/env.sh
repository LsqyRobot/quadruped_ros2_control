# Quadruped ROS2 Control v0.0.1 environment helper.
# Some callers run with nounset (set -u); ROS and colcon setup scripts use
# unset variables. Remember the caller's setting, relax it while sourcing,
# and restore it before returning.
_quadruped_nounset=0
if [ -n "${ZSH_VERSION:-}" ]; then
  if [[ -o nounset ]]; then _quadruped_nounset=1; set +u; fi
else
  case "$-" in
    *u*) _quadruped_nounset=1; set +u ;;
  esac
fi

#
# Usage (bash or zsh):
#   source scripts/env.sh
#
# It activates ROS2 Humble, the colcon workspace in this repository, the
# FastDDS RMW recommended for hardware_unitree_sdk2, and the shared libraries
# installed under /opt by scripts/setup_env.sh.

if [ -n "${BASH_VERSION:-}" ]; then
  _quadruped_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
elif [ -n "${ZSH_VERSION:-}" ]; then
  _quadruped_script_dir="$(cd "$(dirname "${(%):-%x}")" && pwd)"
else
  echo "env.sh: please source this file from bash or zsh" >&2
  return 1 2>/dev/null || exit 1
fi
_quadruped_repo_root="$(cd "${_quadruped_script_dir}/.." && pwd)"

if [ -n "${ZSH_VERSION:-}" ] && [ -f /opt/ros/humble/setup.zsh ]; then
  source /opt/ros/humble/setup.zsh
elif [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "env.sh: ROS2 Humble was not found at /opt/ros/humble" >&2
  echo "       Install ROS2 Humble first, then rerun scripts/setup_env.sh." >&2
  unset _quadruped_script_dir _quadruped_repo_root
  return 1 2>/dev/null || exit 1
fi

if [ -n "${ZSH_VERSION:-}" ] && [ -f "${_quadruped_repo_root}/install/setup.zsh" ]; then
  source "${_quadruped_repo_root}/install/setup.zsh"
elif [ -f "${_quadruped_repo_root}/install/setup.bash" ]; then
  source "${_quadruped_repo_root}/install/setup.bash"
else
  echo "env.sh: workspace is not built yet. Run: bash scripts/build.sh" >&2
fi

# unitree_sdk2 ships its own CycloneDDS shared libraries. ROS2 must use FastDDS
# in the same process, so pin the RMW unless the caller has chosen one.
if [ -z "${RMW_IMPLEMENTATION:-}" ]; then
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
fi

export QUADRUPED_DEPS_ROOT="${QUADRUPED_DEPS_ROOT:-${HOME}/quadruped_deps}"

for _quadruped_lib_dir in /opt/unitree_robotics/lib /opt/mujoco/lib; do
  if [ -d "${_quadruped_lib_dir}" ]; then
    case ":${LD_LIBRARY_PATH:-}:" in
      *":${_quadruped_lib_dir}:"*) ;;
      *) export LD_LIBRARY_PATH="${_quadruped_lib_dir}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" ;;
    esac
  fi
done

# WSLg normally exports DISPLAY=:0. Keep a usable fallback for non-login shells.
if [ -z "${DISPLAY:-}" ] && [ -S /tmp/.X11-unix/X0 ]; then
  export DISPLAY=:0
fi

if [ "${_quadruped_nounset}" = "1" ]; then
  if [ -n "${ZSH_VERSION:-}" ]; then setopt nounset; else set -u; fi
fi

unset _quadruped_script_dir _quadruped_repo_root _quadruped_lib_dir _quadruped_nounset
