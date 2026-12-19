#!/usr/bin/env bash
# Run all base-station ROS tests.
set -eo pipefail
WS="${VISHWA_BASE_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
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
echo "All base checks completed."
