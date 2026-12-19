#!/usr/bin/env bash
# Start the full VISHWA base-station stack (teleop, dashboard, camera viewer, diagnostics).
# Usage: base_start.sh [ros2 launch arguments...]
set -eo pipefail

WS="${VISHWA_BASE_WS:-${HOME}/vishwa_base_ws}"
ROS_SETUP="${VISHWA_ROS_SETUP:-/opt/ros/humble/setup.bash}"
if [ ! -f "${WS}/install/setup.bash" ]; then
  echo "Base workspace install not found: ${WS}/install/setup.bash (build it first: ./scripts/build_workspaces.sh)" >&2
  exit 1
fi

# shellcheck disable=SC1090
source "${ROS_SETUP}"
# shellcheck disable=SC1090
source "${WS}/install/setup.bash"
# shellcheck disable=SC1090
source "${WS}/install/vishwa_base_bringup/lib/vishwa_base_bringup/setup_env.sh"

LOG_DIR="${VISHWA_LOG_DIR:-${HOME}/.ros}"
mkdir -p "${LOG_DIR}"
LAUNCH_PIDFILE="${LOG_DIR}/vishwa_base_launch.pid"

if [ "${VISHWA_SKIP_IP_CHECK:-0}" != "1" ]; then
  if ! ip -4 -o addr show 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | grep -qx "${VISHWA_LOCAL_IP}"; then
    echo "ERROR: local IP ${VISHWA_LOCAL_IP} is not assigned to any interface on this machine." >&2
    echo "       Configure the interface from config/network.yaml or override VISHWA_LOCAL_IP (local tests: 127.0.0.1)." >&2
    exit 1
  fi
fi

if [ "${VISHWA_SKIP_ROVER_WAIT:-0}" != "1" ]; then
  wait_s="${VISHWA_WAIT_ROVER_S:-30}"
  echo "Waiting up to ${wait_s}s for rover ${VISHWA_ROVER_IP} (Discovery Server host)..."
  deadline=$(( $(date +%s) + wait_s ))
  until ping -c 1 -W 1 -q "${VISHWA_ROVER_IP}" >/dev/null 2>&1; do
    if [ "$(date +%s)" -ge "${deadline}" ]; then
      echo "WARNING: rover ${VISHWA_ROVER_IP} did not answer ping within ${wait_s}s; starting base anyway." >&2
      echo "         Verify rover_start.sh is running and the Ubiquiti link is associated." >&2
      break
    fi
    sleep 1
  done
fi

launch_pid=""
cleanup() {
  trap - EXIT INT TERM
  if [ -n "${launch_pid}" ] && kill -0 "${launch_pid}" 2>/dev/null; then
    kill -INT "${launch_pid}" 2>/dev/null || true
    for _ in $(seq 1 120); do
      kill -0 "${launch_pid}" 2>/dev/null || break
      sleep 0.1
    done
    kill -TERM "${launch_pid}" 2>/dev/null || true
  fi
  rm -f "${LAUNCH_PIDFILE}"
}
trap cleanup EXIT INT TERM

echo "Launching base station: ros2 launch vishwa_base_bringup base.launch.py $*"
# env --default-signal resets SIGINT/SIGTERM handling that a non-interactive
# background shell marks as ignored, so the launch process can shut down cleanly.
env --default-signal=INT --default-signal=TERM \
  ros2 launch vishwa_base_bringup base.launch.py "$@" &
launch_pid=$!
echo "${launch_pid}" > "${LAUNCH_PIDFILE}"
set +e
wait "${launch_pid}"
rc=$?
set -e
launch_pid=""
rm -f "${LAUNCH_PIDFILE}"
exit "${rc}"
