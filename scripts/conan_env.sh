# shellcheck shell=bash
# Activate the Conan-managed v0.0.2 runtime (mujoco/4.2.0 + unitree_sdk2's
# bundled libddsc/libddscxx) in the current bash shell.
#
# In v0.0.2 `scripts/env.sh` already activates the Conan runtime automatically,
# so sourcing this file is optional/redundant. It remains as a standalone helper
# for bash shells that added Conan or legacy paths some other way:
#   source scripts/env.sh        # ROS2 + workspace + Conan runtime (v0.0.2 default)
#   source scripts/conan_env.sh  # optional: explicitly re-assert Conan last
#
# By default this also removes the legacy /opt/unitree_robotics/lib and
# /opt/mujoco/lib entries from LD_LIBRARY_PATH. A DT_RUNPATH inside a binary is
# searched AFTER LD_LIBRARY_PATH, so leaving those entries in front would make
# ld.so load the /opt CycloneDDS instead of the Conan-packaged one.
# Set QUADRUPED_CONAN_KEEP_LEGACY_LD=1 to keep the legacy entries as-is.

_quadruped_conan_restore_nounset=0
case "$-" in
  *u*) _quadruped_conan_restore_nounset=1; set +u ;;
esac

if [ -z "${BASH_SOURCE[0]:-}" ]; then
  echo "conan_env.sh: source this file from bash" >&2
  return 1 2>/dev/null || exit 1
fi

_quadruped_conan_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
_quadruped_conan_repo_root="$(cd -- "${_quadruped_conan_script_dir}/.." && pwd)"
_quadruped_conan_venv="${QUADRUPED_CONAN_VENV:-${HOME}/.local/venvs/conan}"
_quadruped_conan_runenv="${_quadruped_conan_repo_root}/build/conan/conanrun.sh"

if [ ! -f "${_quadruped_conan_runenv}" ]; then
  echo "conan_env.sh: ${_quadruped_conan_runenv} is missing." >&2
  echo "              Run: bash ${_quadruped_conan_script_dir}/conan_install.sh" >&2
  if [ "${_quadruped_conan_restore_nounset}" = "1" ]; then set -u; fi
  unset _quadruped_conan_restore_nounset _quadruped_conan_script_dir \
    _quadruped_conan_repo_root _quadruped_conan_venv _quadruped_conan_runenv
  return 1 2>/dev/null || exit 1
fi

if [ -d "${_quadruped_conan_venv}/bin" ]; then
  case ":${PATH}:" in
    *":${_quadruped_conan_venv}/bin:"*) ;;
    *) PATH="${_quadruped_conan_venv}/bin:${PATH}"; export PATH ;;
  esac
fi

# ROS2 must use FastDDS in the same process; unitree_sdk2 ships its own
# CycloneDDS (libddsc.so.0 / libddscxx.so.0). Same invariant as scripts/env.sh.
if [ -z "${RMW_IMPLEMENTATION:-}" ]; then
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
elif [ "${RMW_IMPLEMENTATION}" = "rmw_cyclonedds_cpp" ]; then
  echo "conan_env.sh: warning: RMW_IMPLEMENTATION=rmw_cyclonedds_cpp shares" >&2
  echo "  CycloneDDS sonames with unitree_sdk2's bundled libddsc; prefer rmw_fastrtps_cpp." >&2
fi

# Prepends the Conan package libdirs to LD_LIBRARY_PATH.
# shellcheck disable=SC1091
source "${_quadruped_conan_runenv}"

if [ "${QUADRUPED_CONAN_KEEP_LEGACY_LD:-0}" != "1" ] && [ -n "${LD_LIBRARY_PATH:-}" ]; then
  _quadruped_conan_removed=0
  _quadruped_conan_kept=""
  IFS=':' read -r -a _quadruped_conan_parts <<< "${LD_LIBRARY_PATH}"
  for _quadruped_conan_part in "${_quadruped_conan_parts[@]}"; do
    case "${_quadruped_conan_part}" in
      "" ) ;;
      /opt/unitree_robotics/lib|/opt/mujoco/lib)
        _quadruped_conan_removed=1
        ;;
      *)
        if [ -z "${_quadruped_conan_kept}" ]; then
          _quadruped_conan_kept="${_quadruped_conan_part}"
        else
          _quadruped_conan_kept="${_quadruped_conan_kept}:${_quadruped_conan_part}"
        fi
        ;;
    esac
  done
  export LD_LIBRARY_PATH="${_quadruped_conan_kept}"
  if [ "${_quadruped_conan_removed}" = "1" ]; then
    echo "conan_env.sh: removed legacy /opt/unitree_robotics/lib and /opt/mujoco/lib from LD_LIBRARY_PATH"
  fi
  unset _quadruped_conan_removed _quadruped_conan_kept _quadruped_conan_parts _quadruped_conan_part
fi

echo "conan_env.sh: active; LD_LIBRARY_PATH starts with: ${LD_LIBRARY_PATH%%:*}"
echo "conan_env.sh: conan=${_quadruped_conan_venv}/bin/conan RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset>}"

unset _quadruped_conan_script_dir _quadruped_conan_repo_root \
  _quadruped_conan_venv _quadruped_conan_runenv
if [ "${_quadruped_conan_restore_nounset}" = "1" ]; then set -u; fi
unset _quadruped_conan_restore_nounset
