# Camera Streaming Configuration and Tests

Video uses two independent low-latency RTSP streams from the rover IP cameras directly to the base station. It does **not** pass through ROS 2, DDS, image topics or the Raspberry Pi. The rover only probes each camera's RTSP TCP port for `/camera/<id>/status`.

## 1. Target stream profile

| Parameter | Target | Where configured |
|---|---|---|
| Codec | H.264 (Main profile recommended; H.265 allowed with GStreamer backend) | camera web/ONVIF UI + YAML metadata |
| Resolution | 1280 × 720 | `config/cameras/*.yaml` (`width`, `height`) |
| Frame rate | 20 fps | `fps` |
| Bitrate | ~2000 kbps per camera (4 Mbps total) | `bitrate_kbps`; reduce to 1200–1500 kbps on degraded RF |
| Keyframe interval | 2 s (GOP 40 at 20 fps) | `gop` |
| Audio | disabled | camera UI |
| Transport | RTSP over TCP interleaved default (`rtsp_transport: tcp`); `udp` selectable | `rtsp_transport` |
| Latency | low; viewer uses `-fflags nobuffer -flags low_delay -framedrop` | `vishwa_camera_viewer/viewer.py` |
| Buffering | no DDS/ROS relay, no rover recording/transcoding | design |
| Camera IPs | 192.168.10.101 front, 192.168.10.102 rear | `network.yaml`, camera YAMLs |

The camera **model and RTSP path are unknown placeholders**. Configure the actual cameras through their own web UI/ONVIF tool so the encoder settings above are active; then replace `rtsp_path` in all four files:

- rover: `~/vishwa_rover_ws/src/vishwa_rover_bringup/config/cameras/front.yaml`, `rear.yaml`
- base: `~/vishwa_base_ws/src/vishwa_base_bringup/config/cameras/front.yaml`, `rear.yaml`
- viewer defaults (optional): `~/vishwa_base_ws/src/vishwa_camera_viewer/config/cameras/*.yaml`

The mounted `camera` status metadata (codec/width/height/fps/bitrate) in YAML is the **configured target**, not a measurement. `/camera/<id>/status` reports target values and TCP reachability only; use `ffprobe`/`ffmpeg` to measure actual stream parameters/FPS.

## 2. Credentials

Do not store real passwords in YAML. Set environment variables on the base (and rover if needed) before launching:

```bash
export VISHWA_CAM_FRONT_USER=admin
export VISHWA_CAM_FRONT_PASSWORD='...'
export VISHWA_CAM_REAR_USER=admin
export VISHWA_CAM_REAR_PASSWORD='...'
```

The camera loader builds URLs with URL-encoded credentials for ffplay/GStreamer/ffprobe; logs and status messages only print the masked host/path.

## 3. Which transport: TCP vs UDP?

- `tcp` (default): RTSP control and RTP media interleaved on TCP 554. More robust to packet loss/NAT/firewalls and avoids opening an RTP UDP port range. TCP retransmission can increase latency slightly on a lossy link, but ffplay's `nobuffer/low_delay/framedrop` keeps latency bounded and the low bitrate is small relative to link capacity.
- `udp`: RTP media over configurable even UDP ports (example 5000–5010; exact ports come from camera/SDP). Lower protocol overhead and no head-of-line blocking, but must open the UDP range on firewalls and behaves worse under loss without FEC/retransmission. Use only after testing with `network_check.sh`/`camera_benchmark.sh` and confirming firewall rules.

Switch per camera by changing `rtsp_transport: "udp"` in both rover/base camera YAMLs (or in the base viewer YAML used for URL building). Keep camera status probing unchanged (TCP connect to RTSP port).

## 4. Running the viewer

`camera_viewer_node` loads the base camera YAMLs, subscribes to `/camera/front/status` and `/camera/rear/status`, and opens a viewer only after the rover reports ONLINE (reachable), unless `auto_start_when_reachable: false`.

```bash
source ~/vishwa_base_ws/env.sh
# inside base.launch.py automatically; standalone:
ros2 run vishwa_camera_viewer camera_viewer_node --ros-args \
  --params-file ~/vishwa_base_ws/install/vishwa_base_bringup/share/vishwa_base_bringup/config/camera_viewer.yaml \
  -p config_dir:=$HOME/vishwa_base_ws/install/vishwa_base_bringup/share/vishwa_base_bringup/config/cameras
# choose backend explicitly:
ros2 run vishwa_camera_viewer camera_viewer_node --ros-args -p backend:=ffplay ...
ros2 run vishwa_camera_viewer camera_viewer_node --ros-args -p backend:=gstreamer ...
```

Backends:
- `ffplay`: `ffplay -hide_banner -loglevel warning -nostats -fflags nobuffer -flags low_delay -framedrop -rtsp_transport <tcp|udp> -window_title "VISHWA - <name>" -x 960 -y 540 -left <x> -top <y> -i <url>`
- `gstreamer`: `gst-launch-1.0 -q rtspsrc location=<url> protocols=<tcp|udp> latency=100 drop-on-latency=true ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false` (H.265 uses `rtph265depay/h265parse/avdec_h265`).
- `none`: status monitoring only (auto-selected when no display/backend is available).

The viewer process is killed and restarted after `restart_delay_s` if it exits while the camera is still reported reachable; it is stopped if the camera becomes unreachable. Shutdown on node exit uses process-group SIGTERM/SIGKILL.

## 5. Stream validation commands

### 5.1 Network prerequisites
```bash
ping -c 10 192.168.10.101
ping -c 10 192.168.10.102
~/vishwa_base_ws/scripts/network_check.sh base
# Throughput/loss (start iperf3 -s on rover):
iperf3 -c 192.168.10.20 -u -b 6M -t 20 -i 1
```

### 5.2 Per-camera stream probe + decode benchmark (script)
```bash
CAM_HOST=192.168.10.101 CAM_RTSP_PATH=/your/front/path \
CAM_USER="$VISHWA_CAM_FRONT_USER" CAM_PASS="$VISHWA_CAM_FRONT_PASSWORD" \
CAM_TRANSPORT=tcp DURATION=20 ~/vishwa_base_ws/scripts/camera_benchmark.sh
```
Expected `ffprobe` fields: `codec_name=h264`, `width=1280`, `height=720`, `avg_frame_rate=20/1`, `bit_rate` near 2,000,000; ffmpeg final line `frame= 400 fps=20` (within a small ramp), `bench:` user+sys time much less than 20 s.

### 5.3 Manual commands
```bash
URL="rtsp://$VISHWA_CAM_FRONT_USER:$VISHWA_CAM_FRONT_PASSWORD@192.168.10.101:554/your/path"
ffprobe -v error -rtsp_transport tcp -select_streams v:0 \
  -show_entries stream=codec_name,profile,width,height,avg_frame_rate,bit_rate,pix_fmt -of default=nw=1 "$URL"
ffmpeg -hide_banner -rtsp_transport tcp -fflags nobuffer -flags low_delay -i "$URL" -t 20 -an -f null - -benchmark
ffplay -hide_banner -fflags nobuffer -flags low_delay -framedrop -rtsp_transport tcp -i "$URL"
```
Compare transport:
```bash
ffmpeg -hide_banner -rtsp_transport udp -i "$URL" -t 20 -an -f null -     # look for RTP packet loss warnings/"dup"/"missed"
```
Measure decode CPU/performance:
```bash
/usr/bin/time -v ffmpeg -hide_banner -rtsp_transport tcp -i "$URL" -t 20 -an -f null -
top -H -p $(pgrep -f ffplay)
pidstat -p $(pgrep -d, -f ffplay) 1 20
```
Decode FPS: from ffmpeg's `fps=` line and `frame=` count; for a 20 s capture expect ~400 frames. Latency: compare a stopwatch/millisecond clock in view or use `ffprobe -show_packets` timestamps; end-to-end glass-to-glass latency for RTSP + ffplay typically ~0.2–0.6 s with the low-delay flags; record the measured value for your setup. Do not claim a latency number without measuring.

### 5.4 End-to-end from ROS status
```bash
ros2 topic echo --once /camera/front/status vishwa_interfaces/msg/CameraStatus
ros2 topic echo --once /camera/rear/status vishwa_interfaces/msg/CameraStatus
ros2 topic echo --once /base/diagnostics diagnostic_msgs/msg/DiagnosticArray | grep -A12 'camera'
```
`state: ONLINE` means the rover could open TCP 554, not that the stream decoded.

## 6. Bitrate reduction on degraded signal

Edit width/height/fps/bitrate in both rover and base camera YAMLs and in the camera's encoder UI, then restart camera streams (camera reboot/apply) and the viewer. Suggested fallback: 1280×720@15 fps, 1200–1500 kbps, GOP 30. For severe degradation: 960×540@15, 800 kbps. Re-run `camera_benchmark.sh`, verify loss/latency with `network_check.sh`, and update dashboard/status expectations. Keep total video below ~60% of measured available UDP throughput; never compensate for link loss by increasing bitrate.

## 7. Why video is not in ROS 2 DDS

DDS reliability/history and discovery are tuned for low-rate control/telemetry. Relaying decoded images or even compressed frames through DDS adds serialization, CPU, head-of-line blocking and discovery/traffic load, competing with safety traffic. Keeping RTSP/RTP separate means DDS bandwidth remains Kbit/s and safety commands are not queued behind video. Use ROS image topics only later for on-board vision processing and never forward high-rate image streams over the wireless link.
