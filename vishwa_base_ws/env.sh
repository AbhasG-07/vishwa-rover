#!/usr/bin/env bash
# Source this file to enter the VISHWA base-station ROS 2 environment:
#   source ~/vishwa_base_ws/env.sh
_vishwa_env_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "${_vishwa_env_dir}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${_vishwa_env_dir}/install/setup.bash"
  # shellcheck disable=SC1091
  source "${_vishwa_env_dir}/install/vishwa_base_bringup/lib/vishwa_base_bringup/setup_env.sh"
else
  echo "Base workspace is not built yet: ${_vishwa_env_dir}/install/setup.bash missing" >&2
fi
unset _vishwa_env_dir
