#!/usr/bin/env bash
# Start the discovery server and the full VISHWA rover stack.
# Usage: rover_start.sh [ros2 launch arguments...]
#   e.g. rover_start.sh allow_unverified_config:=true enable_teensy_bridge:=false
set -eo pipefail

WS="${VISHWA_ROVER_WS:-${HOME}/vishwa_rover_ws}"
ROS_SETUP="${VISHWA_ROS_SETUP:-/opt/ros/humble/setup.bash}"
if [ ! -f "${WS}/install/setup.bash" ]; then
  echo "Rover workspace install not found: ${WS}/install/setup.bash (build it first: ./scripts/build_workspaces.sh)" >&2
  exit 1
fi

# shellcheck disable=SC1090
source "${ROS_SETUP}"
# shellcheck disable=SC1090
source "${WS}/install/setup.bash"
# shellcheck disable=SC1090
source "${WS}/install/vishwa_rover_bringup/lib/vishwa_rover_bringup/setup_env.sh"

LOG_DIR="${VISHWA_LOG_DIR:-${HOME}/.ros}"
mkdir -p "${LOG_DIR}"
DISC_PIDFILE="${LOG_DIR}/vishwa_discovery.pid"
LAUNCH_PIDFILE="${LOG_DIR}/vishwa_rover_launch.pid"

if [ "${VISHWA_SKIP_IP_CHECK:-0}" != "1" ]; then
  if ! ip -4 -o addr show 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | grep -qx "${VISHWA_LOCAL_IP}"; then
    echo "ERROR: local IP ${VISHWA_LOCAL_IP} is not assigned to any interface on this machine." >&2
    echo "       Configure the interface from config/network.yaml, or override VISHWA_LOCAL_IP=... (for local tests: 127.0.0.1)." >&2
    echo "       Set VISHWA_SKIP_IP_CHECK=1 only if you know the address is available another way." >&2
    exit 1
  fi
fi

started_discovery=0
if [ -f "${DISC_PIDFILE}" ] && kill -0 "$(cat "${DISC_PIDFILE}")" 2>/dev/null; then
  echo "Discovery server already running (pid $(cat "${DISC_PIDFILE}"))"
else
  echo "Starting Fast DDS Discovery Server on ${VISHWA_DISCOVERY_SERVER_IP}:${VISHWA_DISCOVERY_SERVER_PORT} (id ${VISHWA_DISCOVERY_SERVER_ID})"
  # Use the real server binary so $! is the process that owns the port. The
  # /opt/ros/humble/bin/fastdds wrapper spawns a child without exec, which can
  # leave an orphaned server when only the wrapper PID is signalled.
  if command -v fast-discovery-server >/dev/null 2>&1; then
    nohup fast-discovery-server -i "${VISHWA_DISCOVERY_SERVER_ID}" -l "${VISHWA_DISCOVERY_SERVER_IP}" -p "${VISHWA_DISCOVERY_SERVER_PORT}" \
      > "${LOG_DIR}/vishwa_discovery.log" 2>&1 &
    disc_pid=$!
  else
    nohup bash -c 'exec fastdds discovery "$@"' _ -i "${VISHWA_DISCOVERY_SERVER_ID}" -l "${VISHWA_DISCOVERY_SERVER_IP}" -p "${VISHWA_DISCOVERY_SERVER_PORT}" \
      > "${LOG_DIR}/vishwa_discovery.log" 2>&1 &
    disc_pid=$!
  fi
  echo "${disc_pid}" > "${DISC_PIDFILE}"
  started_discovery=1
  sleep 1
  if ! kill -0 "${disc_pid}" 2>/dev/null; then
    echo "ERROR: Fast DDS Discovery Server failed to start. Log:" >&2
    cat "${LOG_DIR}/vishwa_discovery.log" >&2 || true
    rm -f "${DISC_PIDFILE}"
    exit 1
  fi
fi

launch_pid=""
cleanup() {
  trap - EXIT INT TERM
  if [ -n "${launch_pid}" ] && kill -0 "${launch_pid}" 2>/dev/null; then
    kill -INT "${launch_pid}" 2>/dev/null || true
    for _ in $(seq 1 100); do
      kill -0 "${launch_pid}" 2>/dev/null || break
      sleep 0.1
    done
    kill -TERM "${launch_pid}" 2>/dev/null || true
  fi
  rm -f "${LAUNCH_PIDFILE}"
  if [ "${started_discovery}" = "1" ] && [ -f "${DISC_PIDFILE}" ]; then
    kill -TERM "$(cat "${DISC_PIDFILE}")" 2>/dev/null || true
    rm -f "${DISC_PIDFILE}"
  fi
}
trap cleanup EXIT INT TERM

echo "Launching rover: ros2 launch vishwa_rover_bringup rover.launch.py $*"
# env --default-signal resets SIGINT/SIGTERM handling that a non-interactive
# background shell marks as ignored, so the launch process can shut down cleanly.
env --default-signal=INT --default-signal=TERM \
  ros2 launch vishwa_rover_bringup rover.launch.py "$@" &
launch_pid=$!
echo "${launch_pid}" > "${LAUNCH_PIDFILE}"
set +e
wait "${launch_pid}"
rc=$?
set -e
launch_pid=""
rm -f "${LAUNCH_PIDFILE}"
if [ "${started_discovery}" = "1" ] && [ -f "${DISC_PIDFILE}" ]; then
  kill -TERM "$(cat "${DISC_PIDFILE}")" 2>/dev/null || true
  rm -f "${DISC_PIDFILE}"
fi
exit "${rc}"
