#!/usr/bin/env bash
# Build the VISHWA rover ROS 2 workspace.
set -eo pipefail
WS="${VISHWA_ROVER_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
cd "${WS}"
colcon build --symlink-install --event-handlers console_cohesion+
echo "Built ${WS}. Source it with: source ${WS}/env.sh"
