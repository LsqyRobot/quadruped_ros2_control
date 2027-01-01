# Source this optional overlay from bash or zsh. No changes to scripts/env.sh or to Go2.
if [[ -n "${ZSH_VERSION:-}" ]]; then
  _wheel_file="${(%):-%x}"
  _wheel_shell=zsh
else
  _wheel_file="${BASH_SOURCE[0]}"
  _wheel_shell=bash
fi
_wheel_root="$(cd "$(dirname "$_wheel_file")/.." && pwd)"
source "$_wheel_root/scripts/env.sh" || return 1
_wheel_build="$(realpath -m "${WHEEL_ARM_BUILD_DIR:-$_wheel_root/build/rsi/door}")"
_wheel_setup="$_wheel_build/install/share/ocs2_wheel_arm_controller/local_setup.$_wheel_shell"
if [[ ! -f "$_wheel_setup" ]]; then
  echo 'Run bash scripts/build_wheel_arm.sh first.' >&2
  return 1
fi
source "$_wheel_setup" || return 1
export LD_LIBRARY_PATH="$_wheel_build/install/lib:$_wheel_build/deps/install/lib:${LD_LIBRARY_PATH:-}"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${WHEEL_ARM_DOMAIN_ID:-71}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$_wheel_build/log}"
unset _wheel_root _wheel_build _wheel_setup _wheel_shell _wheel_file
