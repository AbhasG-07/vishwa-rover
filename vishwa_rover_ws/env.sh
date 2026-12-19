#!/usr/bin/env bash
# Source this file to enter the VISHWA rover ROS 2 environment:
#   source ~/vishwa_rover_ws/env.sh
_vishwa_env_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "${_vishwa_env_dir}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${_vishwa_env_dir}/install/setup.bash"
  # shellcheck disable=SC1091
  source "${_vishwa_env_dir}/install/vishwa_rover_bringup/lib/vishwa_rover_bringup/setup_env.sh"
else
  echo "Rover workspace is not built yet: ${_vishwa_env_dir}/install/setup.bash missing" >&2
fi
unset _vishwa_env_dir
