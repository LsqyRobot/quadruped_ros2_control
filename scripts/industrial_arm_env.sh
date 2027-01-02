# Usage: source scripts/industrial_arm_env.sh (bash or zsh).
if [[ -n "${ZSH_VERSION:-}" ]]; then
  _arm_file="${(%):-%x}"
else
  _arm_file="${BASH_SOURCE[0]}"
fi
_arm_root="$(cd "$(dirname "$_arm_file")/.." && pwd)"
source "$_arm_root/scripts/env.sh" || return 1
export ARM_LAB_DIR="$(realpath -m "${ARM_LAB_DIR:-$_arm_root/build/rsi/industrial_arms}")"
export ARM_OCS2_PREFIX="$(realpath -m "${ARM_OCS2_PREFIX:-${WHEEL_ARM_BUILD_DIR:-$_arm_root/build/rsi/door}/deps/install}")"
export ARM_OCS2_REV="$(cat "$ARM_OCS2_PREFIX/../built" 2>/dev/null || echo external)"
export LD_LIBRARY_PATH="$ARM_OCS2_PREFIX/lib:${LD_LIBRARY_PATH:-}"
export CMAKE_PREFIX_PATH="$ARM_OCS2_PREFIX:${CMAKE_PREFIX_PATH:-}"
export PYTHONPATH="$ARM_LAB_DIR/build:$_arm_root/scripts/rsi/industrial_arms:${PYTHONPATH:-}"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_DOMAIN_ID="${ARM_DOMAIN_ID:-72}" ROS_LOG_DIR="$ARM_LAB_DIR/logs/ros"
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_BUILTIN_TRANSPORTS
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML_FILE=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$_arm_root/scripts/rsi/industrial_arms/discovery.xml"
# The profile selects SHM as the only transport. Humble's localhost flag would
# append UDP and a second SHM transport, breaking discovery on this WSL setup.
if [[ ! -s "$FASTRTPS_DEFAULT_PROFILES_FILE" ]]; then
  echo "Missing local-only Fast DDS configuration" >&2
  return 1
fi
export ROS_LOCALHOST_ONLY=0
unset _arm_root _arm_file
