#!/usr/bin/env bash
# Gracefully stop the VISHWA base-station launch started by base_start.sh.
set -u
LOG_DIR="${VISHWA_LOG_DIR:-${HOME}/.ros}"
PIDFILE="${LOG_DIR}/vishwa_base_launch.pid"
if [ ! -f "${PIDFILE}" ]; then
  echo "No base launch pid file at ${PIDFILE}"
  exit 0
fi
pid="$(cat "${PIDFILE}")"
if kill -0 "${pid}" 2>/dev/null; then
  echo "Stopping base launch (pid ${pid})..."
  kill -INT "${pid}" 2>/dev/null || true
  for _ in $(seq 1 120); do
    kill -0 "${pid}" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "${pid}" 2>/dev/null; then
    echo "Base launch did not stop after SIGINT; sending SIGTERM"
    kill -TERM "${pid}" 2>/dev/null || true
    sleep 2
  fi
  if kill -0 "${pid}" 2>/dev/null; then
    kill -KILL "${pid}" 2>/dev/null || true
  fi
fi
rm -f "${PIDFILE}"
echo "Base shutdown complete. Teleop exit/shutdown publishes zero velocity and an E-stop request;"
echo "the rover also latches its own E-stop when /base/heartbeat stops."
