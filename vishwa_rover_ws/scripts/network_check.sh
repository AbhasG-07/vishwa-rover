#!/usr/bin/env bash
# Quick wireless link check for the VISHWA network (ping, loss, jitter).
# Usage: network_check.sh [base|rover]   (auto-detected from local IPs)
set -u
ROLE="${1:-auto}"
if [ "${ROLE}" = "auto" ]; then
  if ip -4 -o addr show 2>/dev/null | grep -q '192\.168\.10\.10/'; then ROLE=base; else ROLE=rover; fi
fi
if [ "${ROLE}" = "base" ]; then
  TARGETS=("rover_radio:192.168.10.3" "rover_pi:192.168.10.20" "camera_front:192.168.10.101" "camera_rear:192.168.10.102")
else
  TARGETS=("base_radio:192.168.10.2" "base_computer:192.168.10.10" "camera_front:192.168.10.101" "camera_rear:192.168.10.102")
fi
echo "Role: ${ROLE}"
ip -brief addr 2>/dev/null || true
echo "Routes:"
ip route 2>/dev/null | head -10
echo
for entry in "${TARGETS[@]}"; do
  name="${entry%%:*}"; ip="${entry##*:}"
  echo "=== ${name} (${ip}) ==="
  if ! ping -c 10 -i 0.2 -W 1 -q "${ip}" 2>&1 | tail -3; then
    echo "  ping failed/unreachable"
  fi
done
if command -v iperf3 >/dev/null 2>&1; then
  echo
  echo "For throughput (loss/jitter) testing run on the peer: iperf3 -s"
  echo "Then on this machine: iperf3 -c <peer> -t 10 -i 1   # TCP"
  echo "UDP test (watch for allowed rate-limited camera bandwidth, e.g. 6M):"
  echo "  iperf3 -c <peer> -u -b 6M -t 20 -i 1"
fi
