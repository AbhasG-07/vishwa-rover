#!/usr/bin/env bash
# Source this file (do not execute) after sourcing the rover workspace install:
#   source /opt/ros/humble/setup.bash
#   source ~/vishwa_rover_ws/install/setup.bash
#   source ~/vishwa_rover_ws/install/vishwa_rover_bringup/lib/vishwa_rover_bringup/setup_env.sh
#
# It renders the Fast DDS profile from network.yaml and exports the ROS/Fast DDS
# environment. Useful overrides:
#   VISHWA_NETWORK_FILE, VISHWA_LOCAL_IP, VISHWA_DISCOVERY_SERVER_IP,
#   VISHWA_DISCOVERY_SERVER_PORT, VISHWA_FASTDDS_PROFILE

if [ "${BASH_SOURCE[0]}" = "${0}" ]; then
  echo "setup_env.sh must be sourced: source ${BASH_SOURCE[0]}" >&2
  exit 1
fi

_vishwa_setup_lib_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_vishwa_setup_share_dir="$(cd "${_vishwa_setup_lib_dir}/../../share/vishwa_rover_bringup" && pwd)"
_vishwa_network="${VISHWA_NETWORK_FILE:-${_vishwa_setup_share_dir}/config/network.yaml}"

if [ ! -f "${_vishwa_network}" ]; then
  echo "VISHWA network config not found: ${_vishwa_network}" >&2
  return 1 2>/dev/null || exit 1
fi

_vishwa_exports="$(python3 - "${_vishwa_network}" <<'PY'
import os
import shlex
import sys

import yaml

with open(sys.argv[1], "r", encoding="utf-8") as handle:
    net = yaml.safe_load(handle)["network"]
rover = net["rover"]
disc = net["discovery"]
values = {
    "VISHWA_ROS_DOMAIN_ID": os.environ.get("VISHWA_ROS_DOMAIN_ID", net["ros_domain_id"]),
    "VISHWA_INTERFACE": os.environ.get("VISHWA_INTERFACE", rover["interface"]),
    "VISHWA_LOCAL_IP": os.environ.get("VISHWA_LOCAL_IP", rover["computer_ip"]),
    "VISHWA_DISCOVERY_SERVER_IP": os.environ.get("VISHWA_DISCOVERY_SERVER_IP", disc["server_ip"]),
    "VISHWA_DISCOVERY_SERVER_PORT": os.environ.get("VISHWA_DISCOVERY_SERVER_PORT", disc["server_port"]),
    "VISHWA_DISCOVERY_SERVER_ID": os.environ.get("VISHWA_DISCOVERY_SERVER_ID", disc["server_id"]),
    "VISHWA_BASE_IP": net["base"]["computer_ip"],
    "VISHWA_CAM_FRONT_IP": net["cameras"]["front"],
    "VISHWA_CAM_REAR_IP": net["cameras"]["rear"],
}
for key, value in values.items():
    print(f"{key}={shlex.quote(str(value))}")
PY
)" || return 1 2>/dev/null || exit 1
eval "${_vishwa_exports}"

_vishwa_profile="${VISHWA_FASTDDS_PROFILE:-${HOME}/.config/vishwa/fastdds_rover.xml}"
if ! python3 "${_vishwa_setup_lib_dir}/render_fastdds_profile.py" \
  --role rover \
  --network "${_vishwa_network}" \
  --template "${_vishwa_setup_share_dir}/dds/fastdds_profile.xml.in" \
  --local-ip "${VISHWA_LOCAL_IP}" \
  --server-ip "${VISHWA_DISCOVERY_SERVER_IP}" \
  --server-port "${VISHWA_DISCOVERY_SERVER_PORT}" \
  --output "${_vishwa_profile}" >/dev/null; then
  echo "Failed to render Fast DDS profile for rover" >&2
  return 1 2>/dev/null || exit 1
fi

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${VISHWA_ROS_DOMAIN_ID}"
export ROS_LOCALHOST_ONLY=0
# Let ROS 2 QoS (from vishwa_common/config/qos_profiles.yaml) stay authoritative.
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
export FASTRTPS_DEFAULT_PROFILES_FILE="${_vishwa_profile}"
export FASTDDS_DEFAULT_PROFILES_FILE="${_vishwa_profile}"
export VISHWA_NETWORK_FILE="${_vishwa_network}"
export VISHWA_FASTDDS_PROFILE="${_vishwa_profile}"
export VISHWA_ROLE="rover"

echo "VISHWA rover environment: ROS_DOMAIN_ID=${ROS_DOMAIN_ID} RMW=${RMW_IMPLEMENTATION}" >&2
echo "  local IP=${VISHWA_LOCAL_IP} (interface hint ${VISHWA_INTERFACE}), discovery server=${VISHWA_DISCOVERY_SERVER_IP}:${VISHWA_DISCOVERY_SERVER_PORT}" >&2
echo "  Fast DDS profile: ${FASTRTPS_DEFAULT_PROFILES_FILE}" >&2

unset _vishwa_setup_lib_dir _vishwa_setup_share_dir _vishwa_network _vishwa_exports _vishwa_profile
