#!/usr/bin/env bash
# Run the no-hardware end-to-end rover+base simulation (fake Teensy/ESP32 on PTYs).
# Uses local loopback DDS profiles and Fast DDS Discovery Server on 127.0.0.1:11811.
# Ensure no other VISHWA stack/discovery server is using port 11811 before running.
set -eo pipefail
WS="${VISHWA_ROVER_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"
export VISHWA_LOCAL_IP=127.0.0.1
export VISHWA_DISCOVERY_SERVER_IP=127.0.0.1
export VISHWA_FASTDDS_PROFILE=/tmp/vishwa_sim_rover.xml
source "${WS}/install/vishwa_rover_bringup/lib/vishwa_rover_bringup/setup_env.sh" >/dev/null
# Also render the base profile for the base launch subprocess (it sources its own env).
source /opt/ros/humble/setup.bash
(
  source "${HOME}/vishwa_base_ws/install/setup.bash"
  VISHWA_LOCAL_IP=127.0.0.1 VISHWA_DISCOVERY_SERVER_IP=127.0.0.1 \
    VISHWA_FASTDDS_PROFILE=/tmp/vishwa_sim_base.xml \
    source "${HOME}/vishwa_base_ws/install/vishwa_base_bringup/lib/vishwa_base_bringup/setup_env.sh" >/dev/null
  python3 "${HOME}/vishwa_base_ws/install/vishwa_base_bringup/lib/vishwa_base_bringup/render_fastdds_profile.py" \
    --role base --network "${HOME}/vishwa_base_ws/install/vishwa_base_bringup/share/vishwa_base_bringup/config/network.yaml" \
    --template "${HOME}/vishwa_base_ws/install/vishwa_base_bringup/share/vishwa_base_bringup/dds/fastdds_profile.xml.in" \
    --local-ip 127.0.0.1 --server-ip 127.0.0.1 --output /tmp/vishwa_sim_base.xml >/dev/null
)
# Reload the rover environment because sourcing the base env inside the subshell does not affect us.
export VISHWA_LOCAL_IP=127.0.0.1 VISHWA_DISCOVERY_SERVER_IP=127.0.0.1 VISHWA_FASTDDS_PROFILE=/tmp/vishwa_sim_rover.xml
source "${WS}/install/vishwa_rover_bringup/lib/vishwa_rover_bringup/setup_env.sh" >/dev/null
exec python3 "${WS}/tests/integration_sim.py" "$@"
