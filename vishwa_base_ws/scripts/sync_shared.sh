#!/usr/bin/env bash
# Copy the shared packages from the rover workspace (canonical source) into the
# base workspace and verify they are byte-identical.
set -euo pipefail
HOME_DIR="${HOME}"
ROVER_WS="${HOME_DIR}/vishwa_rover_ws"
BASE_WS="${HOME_DIR}/vishwa_base_ws"
for pkg in vishwa_interfaces vishwa_common; do
  if [ ! -d "${ROVER_WS}/src/${pkg}" ]; then
    echo "Missing canonical shared package: ${ROVER_WS}/src/${pkg}" >&2
    exit 1
  fi
  rm -rf "${BASE_WS}/src/${pkg}"
  cp -a "${ROVER_WS}/src/${pkg}" "${BASE_WS}/src/${pkg}"
  diff -rq "${ROVER_WS}/src/${pkg}" "${BASE_WS}/src/${pkg}"
  echo "Synced ${pkg} -> ${BASE_WS}/src/${pkg}"
done
echo "Shared packages are identical. Rebuild the base workspace after syncing."
