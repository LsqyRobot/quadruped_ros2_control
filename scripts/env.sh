# Quadruped ROS2 Control v0.0.3 environment helper.
#
# Usage (bash or zsh):
#   source scripts/env.sh
#
# It activates ROS2 Humble, the colcon workspace in this repository, FastDDS,
# and the v0.0.2 external native dependencies managed by Conan
# (MuJoCo 4.2.0 + unitree_sdk2 2.0.0+be1afa8, including its bundled CycloneDDS).
# Conan takes precedence over any legacy /opt libraries.

# Remember the caller's nounset setting; ROS and colcon setup scripts use
# unset variables. Restore it before returning.
_quadruped_nounset=0
if [ -n "${ZSH_VERSION:-}" ]; then
  if [[ -o nounset ]]; then _quadruped_nounset=1; set +u; fi
else
  case "$-" in
    *u*) _quadruped_nounset=1; set +u ;;
  esac
fi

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
  echo "env.sh: workspace is not built yet. Run: bash scripts/setup_env.sh && bash scripts/build.sh" >&2
fi

# unitree_sdk2 ships its own CycloneDDS shared libraries. ROS2 must use FastDDS
# in the same process, so pin the RMW unless the caller has chosen one.
if [ -z "${RMW_IMPLEMENTATION:-}" ]; then
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
fi

export QUADRUPED_DEPS_ROOT="${QUADRUPED_DEPS_ROOT:-${HOME}/quadruped_deps}"

# v0.0.2: activate the Conan-generated runtime environment when present. This
# puts the Conan package/lib directories at the front of LD_LIBRARY_PATH, so
# libmujoco.so.4.2.0 and the bundled CycloneDDS come from the Conan cache
# instead of legacy /opt or /usr/local installations.
_quadruped_conan_runenv="${_quadruped_repo_root}/build/conan/conanrun.sh"
if [ -f "${_quadruped_conan_runenv}" ]; then
  . "${_quadruped_conan_runenv}"

  # Drop inherited legacy entries so they cannot shadow the Conan packages
  # (ld.so searches LD_LIBRARY_PATH before RUNPATH).
  if [ -n "${LD_LIBRARY_PATH:-}" ]; then
    _quadruped_ld_clean="$(printf '%s' "${LD_LIBRARY_PATH}" | tr ':' '\n' | \
      awk 'NF && $0 != "/opt/unitree_robotics/lib" && $0 != "/opt/mujoco/lib" {
             if (!seen[$0]++) { if (out) printf ":"; printf "%s", $0; out=1 }
           }')"
    export LD_LIBRARY_PATH="${_quadruped_ld_clean}"
    unset _quadruped_ld_clean
  fi
  unset _quadruped_conan_runenv
else
  # Fallback for a machine that still has the v0.0.1 /opt installation and no
  # generated Conan environment yet. v0.0.2's documented flow always uses Conan.
  for _quadruped_lib_dir in /opt/unitree_robotics/lib /opt/mujoco/lib; do
    if [ -d "${_quadruped_lib_dir}" ]; then
      case ":${LD_LIBRARY_PATH:-}:" in
        *":${_quadruped_lib_dir}:"*) ;;
        *) export LD_LIBRARY_PATH="${_quadruped_lib_dir}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" ;;
      esac
    fi
  done
  unset _quadruped_lib_dir
fi

# WSLg normally exports DISPLAY=:0. Keep a usable fallback for non-login shells.
if [ -z "${DISPLAY:-}" ] && [ -S /tmp/.X11-unix/X0 ]; then
  export DISPLAY=:0
fi

if [ "${_quadruped_nounset}" = "1" ]; then
  if [ -n "${ZSH_VERSION:-}" ]; then setopt nounset; else set -u; fi
fi

unset _quadruped_script_dir _quadruped_repo_root _quadruped_nounset
