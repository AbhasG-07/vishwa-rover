#!/usr/bin/env bash
# Run all rover ROS tests + firmware host protocol tests (+ optional Arduino compile).
set -eo pipefail
WS="${VISHWA_ROVER_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ ! -f "${WS}/install/setup.bash" ]; then
  echo "Workspace not built. Run scripts/build_workspaces.sh first." >&2
  exit 1
fi
# shellcheck disable=SC1091
source "${WS}/install/setup.bash"
cd "${WS}"
colcon test --event-handlers console_direct- || true
test_results="$(colcon test-result --all --verbose)"
printf '%s\n' "${test_results}"
if printf '%s\n' "${test_results}" | grep -Eq '[1-9][0-9]* (errors|failures)'; then
  echo "ERROR: one or more tests failed (see colcon test-result details above)." >&2
  exit 1
fi

echo "=== Firmware host protocol tests ==="
g++ -std=c++17 -Wall -Wextra -Werror -I"${WS}/firmware/teensy_drive" \
  "${WS}/firmware/teensy_drive/test/test_protocol.cpp" "${WS}/firmware/teensy_drive/serial_protocol.cpp" \
  -o /tmp/vishwa_teensy_protocol_test
/tmp/vishwa_teensy_protocol_test
g++ -std=c++17 -Wall -Wextra -Werror -I"${WS}/firmware/esp32_science" \
  "${WS}/firmware/esp32_science/test/test_protocol.cpp" "${WS}/firmware/esp32_science/serial_protocol.cpp" \
  -o /tmp/vishwa_esp32_protocol_test
/tmp/vishwa_esp32_protocol_test

if [ -n "${VISHWA_ARDUINO_CLI:-}" ] && [ -x "${VISHWA_ARDUINO_CLI}" ]; then
  echo "=== Firmware Arduino compile (${VISHWA_ARDUINO_CLI}) ==="
  ARDUINO_CONFIG_OPTS=()
  if [ -n "${VISHWA_ARDUINO_CONFIG:-}" ]; then
    ARDUINO_CONFIG_OPTS=(--config-file "${VISHWA_ARDUINO_CONFIG}")
  fi
  "${VISHWA_ARDUINO_CLI}" "${ARDUINO_CONFIG_OPTS[@]}" compile --fqbn teensy:avr:teensy41 --warnings all --build-path /tmp/vishwa_teensy_build "${WS}/firmware/teensy_drive"
  "${VISHWA_ARDUINO_CLI}" "${ARDUINO_CONFIG_OPTS[@]}" compile --fqbn esp32:esp32:esp32 --warnings all --build-path /tmp/vishwa_esp32_build "${WS}/firmware/esp32_science"
else
  echo "Skipping Arduino firmware compile (set VISHWA_ARDUINO_CLI=/path/to/arduino-cli and optionally VISHWA_ARDUINO_CONFIG=...)."
fi
echo "All rover checks completed."
