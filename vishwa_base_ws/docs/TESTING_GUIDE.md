# Testing and Validation Guide

Tests are ordered from pure software to loaded hardware. **Do not claim a hardware test passed unless it was executed on the real rover.** Sections 1–2 were executed here; Sections 3+ are procedures still required on the physical system.

## 1. Software tests executed on the build machine

Environment: Ubuntu 22.04.5, ROS 2 Humble, Fast DDS 2.6.12, `arduino-cli` 1.6.1 (downloaded to `/tmp` for validation), Teensy core 1.62.0, ESP32 core 3.3.5, no robot hardware connected.

| Test | Command | Result |
|---|---|---|
| Rover build | `cd ~/vishwa_rover_ws && ./scripts/build_workspaces.sh` | PASS, 11 packages |
| Base build | `cd ~/vishwa_base_ws && ./scripts/build_workspaces.sh` | PASS, 7 packages |
| Rover unit tests | `./scripts/run_tests.sh` (colcon test) | PASS: `Summary: 106 tests, 0 errors, 0 failures` (pytest files: common 24, motor_controller 15, safety 20, science_controller 5, robot_state 4, diagnostics 5, teensy_bridge 6, esp32_bridge 5, camera_bridge 2, rover_bringup 8; remaining entries are per-package CTest wrappers) |
| Base unit tests | `./scripts/run_tests.sh` | PASS: `Summary: 102 tests, 0 errors, 0 failures` (pytest files: common 24, teleop 50 = keyboard core 18 + joystick core 28 + joystick device 4, camera_viewer 3, dashboard 4, diagnostics 3, base_bringup 8; remaining entries are CTest wrappers) |
| Firmware host protocol tests | part of `run_tests.sh` | `teensy_drive host protocol tests: PASS`; `esp32_science host protocol tests: PASS` |
| Teensy firmware compile | `arduino-cli compile --fqbn teensy:avr:teensy41 --warnings all --build-path /tmp/vishwa_teensy_build_cli firmware/teensy_drive` | PASS, `FLASH: code:15732, data:6088 ... RAM1 free 484192` |
| ESP32 firmware compile | `arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all --build-path /tmp/vishwa_esp32_build_cli firmware/esp32_science` | PASS, `295367 bytes (22%) program, 21240 bytes (6%) RAM` |
| Fast DDS XML load | `timeout 2 fastdds discovery -i 0 -l 127.0.0.1 -p 11811 -x /tmp/vishwa_test_rover.xml` | PASS: `Server is running`, no XMLPARSER errors |
| Discovery Server pub/sub | local 127.0.0.1 profile, `/vishwa_dds_test` String pub/echo | PASS: echo received `data: hello` |
| Launch config gate | `ros2 launch vishwa_rover_bringup rover.launch.py` on placeholder config | PASS (refused with validation error as designed) |
| Rover smoke launch (placeholders, offline serial) | `rover.launch.py allow_unverified_config:=true` | PASS after fixes: 8 nodes, `/rover/status`, `/diagnostics`, camera status, E-stop topics verified |
| Base smoke launch (teleop disabled) | `base.launch.py allow_unverified_config:=true enable_teleop:=false` | PASS after fixes: dashboard receives rover status/camera status, diagnostics running |
| Teleop terminal backend in PTY | pty.spawn `teleop_node backend:=terminal`, send ESC | PASS after `tap()` fix: clean exit, zero + E-stop request published |
| **End-to-end simulation** | `tests/run_integration_sim.sh` | **PASS, 21 checks** (details below; rerun after clean rebuild) |
| Start/shutdown scripts | `rover_start.sh config_dir:=<verified test config>` then `rover_shutdown.sh`; `base_start.sh enable_teleop:=false` then `base_shutdown.sh` (loopback profiles, `VISHWA_SKIP_*`) | PASS: nodes launched, stopped cleanly, 0 leftover node or Discovery Server processes, UDP 11811 released |
| Teleop unit count / terminal named keys | included in `test_core.py` | PASS (named `space`/`escape` handling regression test) |
| Gamepad mapping/deadman logic | `vishwa_teleop/test/test_joystick_core.py` | PASS (28 tests): deadman, analog deadzone/expo, A stop, unconditional B E-stop, D-pad servo/preset selection, X apply, RB+D-pad/C pump toggles, all-off, Start x2 reset, initial-event suppression, disconnect inhibition |
| Linux joystick parser | `vishwa_teleop/test/test_joystick_device.py` | PASS (4 tests): js_event decode, fragmentation, missing device errors |
| Live Kzly Gamepad read | Python `LinuxJoystick` opened `/dev/input/by-id/usb-Kzly_Gamepad-joystick` | PASS: name `Kzly Gamepad`, axes=8, buttons=15, initial events consumed, initial command (0,0), no E-stop request. Physical stick/button presses were **not** exercised automatically. |
| Live joystick node start/stop | `timeout -s INT 4 ros2 run vishwa_teleop joystick_node ...` (loopback profile) | PASS: logged `Opened joystick 'Kzly Gamepad' ... (axes=8, buttons=15)`; SIGINT logged zero + E-stop request and exited; 0 leftover processes |

The simulation (`tests/integration_sim.py`) creates PTY fake Teensy/ESP32 devices speaking the real protocols, uses the real `rover.launch.py` + `base.launch.py` (teleop disabled; the test publishes `/base/heartbeat`, `/cmd_vel`, science commands), a local Discovery Server, and verifies:

1. Bridge links become healthy; motion stays disabled with no base heartbeat (`WAITING_FOR_BASE`).
2. Base heartbeat starts → `READY`, Teensy armed `ACTIVE`.
3. `/cmd_vel` forward → six-wheel commands with non-zero target; Teensy feedback RPM observed; zero command immediately sets `enable_mask=0`; `/wheel/odometry` integrates forward motion (`max_x > 0.05 m`).
4. Pump 2 ON/OFF reflected in `/science/pump_status` and fake ESP32 relay mask; servo 3 preset 3 reaches 135° via firmware slew; out-of-limit direct angle rejected before reaching ESP32.
5. Pump 4 ON then E-stop request → Pi, Teensy and ESP32 latch; all pumps OFF; servos commanded safe; wheel commands zero. Unconfirmed reset refused; confirmed reset succeeds; system returns `READY`; pumps remain OFF; Teensy re-arms.
6. Science reset service: unconfirmed refused; confirmed returns success, all pumps OFF and servos safe.
7. Base heartbeat stops → Pi latches `base_link_loss` without any base message, wheel commands zero, Teensy E-stop asserted; reset refused while base heartbeat missing; heartbeat returns + confirmed reset → `READY`.

Run it yourself:

```bash
source ~/vishwa_rover_ws/env.sh
# ensure no VISHWA stack or Discovery Server is using UDP 11811 first
~/vishwa_rover_ws/tests/run_integration_sim.sh
echo $?   # 0
```

## 2. Unit test coverage map

| Package | Test file | What is covered |
|---|---|---|
| vishwa_common | `test_protocol.py`, `test_qos.py`, `test_cameras.py` | CRC vector, wire layout, byte-by-byte/split marker parsing, CRC/version/length rejection + resync, max payload; QoS YAML values; camera config validation, credential env URL + masking, duplicates |
| vishwa_teleop | `test_core.py` | keymap collision validation; forward/reverse/release zero; SHIFT slow / CTRL normal override; turn/rotate/arcs/clamping; SPACE immediate stop and re-press; focus loss; terminal pulses, uppercase slow, named `space`/`escape`; terminal auto-repeat suppression; pump startup grace, feedback-only toggle, no interference with movement, E-stop blocking; F all-pumps-off; 1–9 servo mapping; R R confirm timing and E-stop refusal; ESC exit; custom keymap |
| vishwa_safety | `test_safety_core.py` | initial state not allowed/not latched; healthy allowed; required ESP32 flag; link-loss latches (base, Teensy status, feedback, ESP32, motor controller); cmd_vel staleness does not latch; E-stop request source retention; Teensy fault states; ESP32 watchdog; reset confirmation/links; reset grace and re-latch on persistent fault; config validation |
| vishwa_motor_controller | `test_kinematics.py` | forward mapping, rotation signs, arc, saturation ratio, custom mapping/polarity, zero disable, config validation, clamping/deadband, accel/decel limits, immediate zero, feedback conversion, both-side encoder requirement, polarity, midpoint rotation |
| vishwa_science_controller | `test_validation.py` | per-servo limit validation, presets/hold/detach/safe don't need angle, channel bounds, pump validation and bit mapping |
| vishwa_robot_state | `test_state.py` | sysfs battery reading/charging/missing/invalid; state label precedence |
| vishwa_camera_bridge | `test_probe.py` | TCP probe unreachable/reachable loopback |
| vishwa_camera_viewer | `test_viewer.py` | backend selection, ffplay low-latency flags/transport/window, GStreamer H.264/H.265 pipelines |
| vishwa_dashboard | `test_dashboard_format.py` | full lines, stale/unknown reporting, latched E-stop, unconfigured pumps, compact summary |
| vishwa_diagnostics (base) | `test_network_diag.py` | ping output parser, rolling loss/avg/jitter, history validation |
| vishwa_diagnostics (rover) | `test_system_stats.py` | CPU delta, memory, thermal, disk, network counters |
| bringup packages | `test_config_validator.py` | placeholder gate, structural validation, geometry/speed/channel/keymap/network/battery/camera errors |

## 3. Stage 1 — Platform verification (run on both machines)

```bash
source /opt/ros/humble/setup.bash
ros2 pkg list | grep vishwa
ros2 interface show vishwa_interfaces/msg/RoverStatus
ros2 interface show vishwa_interfaces/srv/ResetEmergencyStop
source ~/vishwa_rover_ws/env.sh     # or base
ros2 doctor --report | head -40
ros2 pkg executables | grep vishwa
```
Expected: rover lists 11 vishwa packages, base 7; interface fields match the definitions in `vishwa_interfaces/msg` and `vishwa_interfaces/srv`; executables include `motor_controller`, `teensy_bridge`, `esp32_bridge`, `science_controller`, `robot_state`, `safety_manager`, `diagnostics_node`, `camera_status` (rover) / `teleop_node`, `dashboard_node`, `camera_viewer_node`, `diagnostics_node` (base). Run `run_tests.sh` on each.

## 4. Stage 2 — Base ↔ rover communication

1. Start rover and base as in `INSTALLATION_GUIDE.md` (bench with `allow_unverified_config:=true` if hardware not ready).
2. On base:
   ```bash
   source ~/vishwa_base_ws/env.sh
   ros2 node list
   ros2 topic echo --once /rover/status vishwa_interfaces/msg/RoverStatus
   ros2 topic echo --once /rover/heartbeat vishwa_interfaces/msg/Heartbeat
   ros2 topic echo --once /camera/front/status vishwa_interfaces/msg/CameraStatus
   ros2 topic echo --once /base/diagnostics diagnostic_msgs/msg/DiagnosticArray
   ```
   Expected: rover nodes visible; `RoverStatus` fields update (hardware flags false until real/emulated boards online); heartbeat source `rover_safety`; camera state ONLINE when camera reachable, else UNREACHABLE/DISABLED; diagnostics show ping RTT/loss.
3. Teleop: start `teleop_node` (keyboard); UI shows links, E-stop CLEAR, rover state. Drive commands appear on base as `/cmd_vel`. With hardware not ready, rover `state=HARDWARE_LINKS_DOWN`, motion not allowed — expected. For gamepad mode stop keyboard teleop first and start `joystick_node` / `base.launch.py enable_teleop:=false enable_joystick:=true`; UI should show `JOYSTICK CONNECTED 'Kzly Gamepad'`, and with LB held + left stick up `/cmd_vel.linear.x` becomes positive. See `GAMEPAD_MAPPING.md` for the button commissioning list.
4. Network disconnect test: on the running rover with a latched-free state, unplug Ethernet/power off rover rocket for 2 s. Expected within ~0.7 s: rover `state=ESTOP_LATCHED`, `source=base_link_loss`; motors/pumps off; base dashboard sees OFFLINE/stale. Reconnect, restart teleop, run confirmed reset, verify READY.

## 5. Stage 3 — Teensy HIL (wheels raised, motor power fused/limited)

Preconditions: firmware pins/limits filled, `VISHWA_DRIVER_PWM_DIR` selected, bench supply current limit, physical E-stop in circuit, `wheels off ground`, configuration VERIFIED or `allow_unverified_config:=true` for diagnostics only.

1. **Serial connection**: `ls -l /dev/vishwa-teensy`; `ros2 topic echo --once /motor/status vishwa_interfaces/msg/MotorStatus` → `state_name: BOOT_SAFE` or `ACTIVE`, `configured_mask: 63`, fault mask 0.
2. **Command parsing / arming**: use the simulator-style heartbeat or real base teleop; with safety healthy, observe `/wheel/commands` and bridge log; `/motor/status.state_name` becomes `ACTIVE`. Verify `consecutive_errors` stays 0.
3. **Individual motor test** (one wheel at a time, low duty): temporarily use a dedicated test YAML with only one motor enabled? Safer: use rover `motors.yaml` with other wheels disconnected/current-limited and send small `/cmd_vel`:
   ```bash
   ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
   ```
   Expected: all six wheels turn forward slowly (or only connected channel), directions match `MOTOR_INVERT_DIRECTION`; `WheelFeedback measured_rpm` positive. Reverse sign `x: -0.05`. Check one channel's `duty_permille` scaling.
4. **Encoder feedback**: spin each wheel forward by hand/command; `/wheel/feedback.measured_rpm` positive and `encoder_valid_mask` bit set for configured channels; counts change. Verify 10 turns ≈ 10 × `ENCODER_COUNTS_PER_WHEEL_REV`.
5. **Watchdog**: with motors commanded (wheels raised), `sudo pkill -INT -f teensy_bridge` or unplug USB. Expected: wheels stop within ~0.25 s; restart bridge; `/motor/status.state_name` shows `WATCHDOG_LATCHED` until confirmed `/rover/reset_emergency_stop`; after reset + zero command ACTIVE again.
6. **Physical E-stop**: press mushroom button while commanded; drive power/enable removed immediately, independent of software. Release and confirm reset path.
7. **Driver fault input** (if wired): pull fault line active → `DRIVER_FAULT`, PWM off; reset refused until fault clears.

## 6. Stage 4 — ESP32 HIL (pumps disconnected or on safe loads first)

1. **Serial/status**: `ros2 topic echo --once /science/pump_status ...` → `configured_mask: 31`, `esp32_state` 0/1, `on_mask: 0` at boot. `/science/servo_status` shows safe target/position and `attached_mask`.
2. **Servo test one channel at a time** using teleop presets 1–9 or:
   ```bash
   ros2 topic pub --once /science/servo_command vishwa_interfaces/msg/ScienceServoCommand \
     "{servo_id: 1, command: 0, angle_deg: 90.0}"
   ```
   Expected: smooth non-blocking slew, stops at configured limits; out-of-limit angle (e.g. 175° with max 170°) rejected, no motion. Verify presets match firmware `SERVO_PRESETS_DEG`. Test SAFE (6), HOLD (4), DETACH (5) with care (detached servo may fall under load).
3. **Relay test without pumps**: monitor each relay with a lamp/multimeter; toggle pumps 1–5 via teleop Z/X/C/V/B; verify `/science/pump_status.on_mask` and relay_mask match actual outputs, and only one channel changes. `F` turns all off.
4. **Pump control**: connect one pump at a time with fused supply; verify ON/OFF/toggle state, no auto-ON at ESP32 boot or reset, `F` all off.
5. **Timeout**: while a pump is ON, kill `esp32_bridge` or unplug USB. Expected: pump OFF within ~0.5 s; `watchdog_latched=1`; Pi latches E-stop; after reconnect + confirmed reset, pump stays OFF until a fresh ON command.
6. **E-stop**: press base exit/request or physical E-stop; pumps OFF immediately, servos go safe; verify reset leaves pumps OFF.

## 7. Stage 5 — Six-motor coordinated movement, odometry, recovery

Preconditions: all configs VERIFIED, wheels on ground in open area, physical E-stop with operator, teleop/dashboard running, low speeds first.

1. **Straight forward** 2 m at slow speed: all six wheels drive forward; rover tracks straight; `/wheel/odometry` x increases; measure tape distance vs odometry, adjust `wheel_radius_m` if scale error is uniform.
2. **Reverse**, **turn left/right arcs**, **rotate in place CCW/CW**: verify directions match W/S/A/D/Q/E; adjust `motor_polarity`/firmware inversion if a wheel fights.
3. **Odometry calibration**: command a 360° in-place rotation (use controlled short commands or a small script publishing angular twist at 20 Hz while monitoring `/wheel/odometry` yaw with `ros2 topic echo`). If measured yaw is less than 2π, increase `skid_steer_track_scale` (effective track width), tune from repeated spins on the actual surface. Check straight-line yaw drift.
4. **Command timeout**: drive slowly, stop publishing `/cmd_vel` (release or kill teleop). Rover stops within ~0.25 s (motor controller) and latches if base heartbeat also stops.
5. **Emergency stop** during motion: SPACE stops wheels immediately; ESC/exit or E-stop request latches all layers; physical E-stop removes drive power. Verify recovery only via confirmed reset.
6. **Wireless loss simulation** while moving (preferably at low speed, wheels raised or constrained): power off link; rover stops itself without any base message; status shows `base_link_loss`. Restore link, verify reset refused without heartbeat, accepted with heartbeat, pumps remain off.
7. **Startup safety**: power rover first, then base; verify rover stays READY only after base heartbeat and motors do not move until keys held. Power cycle ESP32/Teensy: verify safe boot states.

## 8. Stage 6 — Cameras, concurrent load, resources

1. On base, `network_check.sh`, then per camera:
   ```bash
   CAM_HOST=192.168.10.101 CAM_RTSP_PATH=/actual/path CAM_USER=... CAM_PASS=... \
     DURATION=20 ~/vishwa_base_ws/scripts/camera_benchmark.sh
   ```
   Expected ffprobe: `codec_name=h264`, `width=1280`, `height=720`, `avg_frame_rate=20/1`, bit_rate ≈ 2,000,000. ffmpeg summary: `frame= 400 fps≈20`, no sustained dropped frames; `bench:` shows CPU time comfortably below real time.
2. View both streams with `base.launch.py` / `camera_viewer_node` and teleop running. Expected: two independent low-latency windows; camera status ONLINE; controls responsive.
3. While driving and both streams active, record:
   ```bash
   # base
   top -b -n 1 -p $(pgrep -d, -f 'teleop_node|dashboard_node|camera_viewer_node|ffplay')
   pidstat -dru -p $(pgrep -d, -f 'ffplay') 1 30
   # rover
   ros2 topic echo --once /diagnostics diagnostic_msgs/msg/DiagnosticArray
   ```
   Expected: Rover system diagnostics OK (CPU/memory/temp/disk thresholds), `/rover/status` stays ~5 Hz, teleop command latency low, no watchdog latches. Network loss test while video active: rover latches base_link_loss.
4. **Bitrate degradation**: reduce both cameras to 1280×720@15 fps / 1200 kbps (or 960×540@15), update YAMLs, restart camera streams/viewer; confirm smooth video/control. Document chosen profile.
5. **Wireless camera + DDS isolation check**: `ros2 topic list`/bandwidth tools should show no image topics; `iftop`/`nload` on base shows ~4 Mbps video + Kbit/s DDS.

## 9. Stage 7 — Long-duration soak

Run the full stack for at least 30 minutes with periodic short drives and occasional pump/servo actions, both cameras streaming. Monitor `/diagnostics`, `/base/diagnostics`, `free -m`, CPU temperature, DDS loss, any `MotorFault` messages, and reconnect events. Expected: no uncommanded motion/pump activation, no watchdog latches, stable memory, no log growth runaway. Record results with date, hardware revision, firmware commit/version, config checksums.

## 10. Troubleshooting and reporting test results

- On any failure, capture the commands' output plus `~/.ros/log/latest/`, `/diagnostics` and `/base/diagnostics`, teleop STATUS line, and exact config/firmware version.
- Never "fix" a failing safety test by disabling the watchdog or bypassing the reset service; fix the root cause or document a reviewed design change.
- For every test record: test ID, date/time, operator, hardware connected, command/script, observed output, PASS/FAIL/BLOCKED. Mark hardware tests **NOT RUN** when the hardware is unavailable.
