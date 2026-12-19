#!/usr/bin/env bash
# Probe and decode one VISHWA camera stream without publishing video via ROS.
# Usage:
#   CAM_HOST=192.168.10.101 CAM_RTSP_PATH=/your/path [CAM_USER=... CAM_PASS=...] \
#     [CAM_TRANSPORT=tcp|udp] [DURATION=15] ./camera_benchmark.sh [stream_index]
# stream_index defaults to 0 for ffprobe.
set -euo pipefail
HOST="${CAM_HOST:-192.168.10.101}"
PATH_PART="${CAM_RTSP_PATH:-/PLACEHOLDER_RTSP_PATH}"
PORT="${CAM_RTSP_PORT:-554}"
TRANSPORT="${CAM_TRANSPORT:-tcp}"
DURATION="${DURATION:-15}"
USER_NAME="${CAM_USER:-}"
PASS_WORD="${CAM_PASS:-}"
STREAM_INDEX="${1:-0}"

URL="$(VISHWA_URL_USER="${USER_NAME}" VISHWA_URL_PASS="${PASS_WORD}" VISHWA_URL_HOST="${HOST}" VISHWA_URL_PORT="${PORT}" VISHWA_URL_PATH="${PATH_PART}" python3 - <<'PY'
import os
from urllib.parse import quote
user = os.environ["VISHWA_URL_USER"]
password = os.environ["VISHWA_URL_PASS"]
auth = ""
if user:
    auth = quote(user, safe="")
    if password:
        auth += ":" + quote(password, safe="")
    auth += "@"
print(f"rtsp://{auth}{os.environ['VISHWA_URL_HOST']}:{os.environ['VISHWA_URL_PORT']}{os.environ['VISHWA_URL_PATH']}")
PY
)"
echo "Probing ${HOST}:${PORT}${PATH_PART} over RTSP/${TRANSPORT} (credentials not displayed)"
ffprobe -v error -rtsp_transport "${TRANSPORT}" -select_streams "v:${STREAM_INDEX}" \
  -show_entries stream=codec_name,profile,width,height,avg_frame_rate,bit_rate,pix_fmt \
  -of default=noprint_wrappers=1 "${URL}" || {
    echo "ffprobe failed: check path/credentials/reachability (network_check.sh)." >&2
    exit 1
  }
echo
echo "Decoding for ${DURATION}s (look at final frame= line for actual fps and 'bench:' for CPU time):"
ffmpeg -hide_banner -loglevel info -rtsp_transport "${TRANSPORT}" -fflags nobuffer -flags low_delay \
  -analyzeduration 1000000 -probesize 1000000 -i "${URL}" -t "${DURATION}" -an -sn -dn -f null - -benchmark
echo
echo "On the base station also run: top -H -p \$(pgrep -f ffplay)  and  pidstat -p \$(pgrep -f ffplay) 1"
