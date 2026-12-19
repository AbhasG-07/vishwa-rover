#!/usr/bin/env bash
# Gracefully stop the VISHWA rover launch and discovery server started by rover_start.sh.
set -u

LOG_DIR="${VISHWA_LOG_DIR:-${HOME}/.ros}"
LAUNCH_PIDFILE="${LOG_DIR}/vishwa_rover_launch.pid"
DISC_PIDFILE="${LOG_DIR}/vishwa_discovery.pid"

stop_pid() {
  local pid="$1" name="$2" wait_tenths="${3:-100}"
  if ! kill -0 "${pid}" 2>/dev/null; then
    return 0
  fi
  echo "Stopping ${name} (pid ${pid})..."
  kill -INT "${pid}" 2>/dev/null || true
  for _ in $(seq 1 "${wait_tenths}"); do
    kill -0 "${pid}" 2>/dev/null || { echo "${name} stopped"; return 0; }
    sleep 0.1
  done
  echo "${name} did not stop after SIGINT; sending SIGTERM"
  kill -TERM "${pid}" 2>/dev/null || true
  for _ in $(seq 1 30); do
    kill -0 "${pid}" 2>/dev/null || { echo "${name} stopped"; return 0; }
    sleep 0.1
  done
  echo "${name} still alive; sending SIGKILL"
  kill -KILL "${pid}" 2>/dev/null || true
}

if [ -f "${LAUNCH_PIDFILE}" ]; then
  stop_pid "$(cat "${LAUNCH_PIDFILE}")" "rover launch" 150
  rm -f "${LAUNCH_PIDFILE}"
else
  echo "No rover launch pid file at ${LAUNCH_PIDFILE}"
fi

# The start script normally stops the discovery server itself. Clean up here if it was left behind.
if [ -f "${DISC_PIDFILE}" ]; then
  disc_pid="$(cat "${DISC_PIDFILE}")"
  if kill -0 "${disc_pid}" 2>/dev/null && tr '\0' ' ' < "/proc/${disc_pid}/cmdline" 2>/dev/null | grep -q "fastdds discovery"; then
    stop_pid "${disc_pid}" "discovery server" 30
  fi
  rm -f "${DISC_PIDFILE}"
fi
echo "Rover shutdown complete. Teensy/ESP32 watchdogs de-energise outputs if any bridge is still silent."
