# Troubleshooting Guide

Use `source ~/vishwa_rover_ws/env.sh` or `source ~/vishwa_base_ws/env.sh` in every shell before ROS commands. Most "topic not found" problems are environment or Discovery Server problems.

## 1. Build and launch

| Symptom | Likely cause | Diagnosis / fix |
|---|---|---|
| `colcon build --symlink-install` fails creating symlink for `vishwa_interfaces/.../vishwa_interfaces` (Is a directory) | Existing non-symlink build directory | `rm -rf build install log` then rebuild with `--symlink-install` |
| `rosidl_generate_interfaces() ... dependency 'std_msgs' has not been found` | Missing `find_package(std_msgs REQUIRED)` | Already fixed in CMake; use current sources |
| Launch aborts: `config_status is 'UNVERIFIED_PLACEHOLDERS'` | Intentional configuration gate | Fill and verify hardware values, set `config/metadata.yaml` `config_status: VERIFIED`; bench only: `allow_unverified_config:=true` |
| Launch validation lists `rtsp_path is still a placeholder` | Base `metadata.yaml` set `VERIFIED` before RTSP paths edited | Put real RTSP paths in base `config/cameras/*.yaml` |
| `setup.bash: AMENT_TRACE_SETUP_FILES: unbound variable` | A script sourcing ROS setup under `set -u` | Use workspace scripts (fixed to `set -eo pipefail`); or `set +u` around `source /opt/ros/humble/setup.bash` |
| Node crashes with `can't set attribute 'publishers'` | Older camera_status used a name reserved by `rclpy.node.Node` | Fixed: attribute is `camera_publishers`; rebuild `vishwa_camera_bridge` |
| `dashboard_node terminated: invalid literal for int() ... b'\x02'` | `DiagnosticStatus.level` is `bytes` in ROS 2 Python | Fixed in dashboard; rebuild `vishwa_dashboard` |
| `science_controller terminated: ... no attribute '_pump_state_time'` | Typo fixed in science_controller | Rebuild `vishwa_science_controller` |
| Teleop terminal backend: SPACE reverses or ESC does not exit | Old `tap()` took first character of named keys (`space` → `s`, `escape` → `e`) | Fixed: `tap()` uses the full key name; rebuild `vishwa_teleop`; test `test_terminal_named_keys_space_and_escape` |
| `rover_start.sh` / `base_start.sh` fail with `AMENT_TRACE_SETUP_FILES: unbound variable` | `set -u` with ROS setup | Fixed: scripts use `set -eo pipefail` |
| Shutdown leaves orphan nodes / `kill -INT` does nothing | Background jobs in non-interactive shells inherit ignored SIGINT | Fixed: start scripts launch via `env --default-signal=INT --default-signal=TERM`; verify via `rover_start.sh`/`rover_shutdown.sh` |
| Launch starts `motor_controller` but it exits immediately | Invalid `motors.yaml` (zero geometry, bad masks) | Check launch log; call validator; correct `motors.yaml` |
| Port 11811 already in use | Another Discovery Server/test stack running | `ss -lunp | grep 11811`; stop old stack (`rover_shutdown.sh`, integration sim); restart |

## 2. DDS / network

| Symptom | Likely cause | Diagnosis / fix |
|---|---|---|
| `ros2 node list` shows only local nodes / no rover topics | Wrong environment (missing env.sh), wrong domain, wrong Fast DDS profile, Discovery Server not running | On both: `echo $ROS_DOMAIN_ID $RMW_IMPLEMENTATION $FASTRTPS_DEFAULT_PROFILES_FILE` → `25 rmw_fastrtps_cpp ...`. Rover: `ss -lunp | grep 11811`, `cat ~/.ros/vishwa_discovery.log`. Base: `ping 192.168.10.20`, check generated XML has base local IP and server 192.168.10.20:11811 |
| XMLPARSER errors at startup / nodes fall back to multicast | Profile syntax wrong or stale generated file | Re-render with `render_fastdds_profile.py`; validate with `timeout 2 fastdds discovery -i 0 -l 127.0.0.1 -p 11811 -x <file>`; ensure `<interfaceWhiteList><address>LOCAL_IP</address></interfaceWhiteList>` and `RemoteServer` uses `metatrafficUnicastLocatorList/locator/udpv4` |
| `ros2 topic list` shows only `/parameter_events` `/rosout` while nodes run | Discovery Server CLIENT participants do not receive full graph without matching subscriptions | Use `ros2 node list` or `ros2 topic echo --once /rover/status vishwa_interfaces/msg/RoverStatus`; for full CLI introspection use a temporary `SUPER_CLIENT` XML profile |
| Nodes running but no data | Fast DDS transport whitelist IP is not assigned on that interface, or Wi-Fi/other interface selected | `ip -brief addr`; regenerate profile with the actual `computer_ip` (`VISHWA_LOCAL_IP`); `ip route get 192.168.10.20`; firewall |
| Works locally but not over radio | Multicast-dependent config, firewall, wrong radio mode, cameras on wrong subnet | Confirm discovery server + unicast; `network_check.sh base`; check Rocket bridge mode/association; open UDP 11811 and 13650–13850 |
| `ros2 topic echo` connects but no messages | QoS mismatch | All nodes use profiles from `qos.yaml`; CLI `echo` adapts to publisher QoS. For custom Python tools use `qos_profile("telemetry")` / correct profile for topic |
| Base diagnostics says `Missing rover node(s)` | Rover node crashed, discovery incomplete, or teleop intentionally disabled | Check rover launch log; `ros2 node list` on base; disable/ignore expected nodes that are intentionally off |
| Strong latency/loss or camera freezes | Wireless saturation / poor RF | `network_check.sh`, `iperf3 -u -b 2M`, lower camera bitrate (`config/cameras/*.yaml`), verify DSCP/qdisc/radio WMM, check antennas/alignment/channel |

## 3. Serial bridges and firmware

| Symptom | Likely cause | Diagnosis / fix |
|---|---|---|
| `serial port /dev/vishwa-teensy unavailable: No such file or directory` | udev rule not installed / placeholders not replaced / USB unplugged | `ls -l /dev/ttyACM* /dev/vishwa-*`; replace `udev/99-vishwa.rules` placeholders with real VID/PID/serial; reload udev; or temporarily set `port:` in YAML to `/dev/ttyACM0` (ensure correct device!) |
| `Permission denied` on serial | User not in `dialout` | `sudo usermod -aG dialout $USER`, re-login; verify rule `GROUP="dialout", MODE="0660"` |
| `Teensy serial link closed: write failed: Write timeout` repeatedly | Too many readers/owners on port, flaky USB cable/hub, or firmware not draining serial | Ensure only `teensy_bridge` opens the port; use a good USB cable/hub with sufficient power; check firmware compiled with matching protocol; monitor logs |
| `/motor/status` stuck `STATE_OFFLINE` | Bridge cannot open port, firmware not running, wrong device, baud not relevant for USB CDC | Check bridge warnings; `stty -F /dev/vishwa-teensy 115200 raw -echo` and `xxd` (stop bridge first) should show frames starting `aa 55 01` |
| `/motor/status` `BOOT_SAFE`, `configured_mask: 0`, faults `DRIVER_UNCONFIGURED` | Firmware still on default `VISHWA_DRIVER_UNASSIGNED` or pins −1 | Fill `firmware/teensy_drive/config.h`, set `VISHWA_MOTOR_DRIVER_TYPE=VISHWA_DRIVER_PWM_DIR`, reflash |
| Teensy latches `WATCHDOG_LATCHED` | Bridge blocked, USB issue, wrong baud/framing, firmware crash | Check bridge process; if stable, verify protocol version both sides (1); reset requires confirmed service; check `consecutive_errors` |
| Motors do not move though `/wheel/commands` non-zero | Safety gate, hardware E-stop, driver fault, motor power, wrong polarity, PWM frequency unsupported on chosen pin | Check `/rover/safety_state` (`motion_allowed`), `/rover/emergency_stop`, `/motor/status.state`, physical E-stop and fuses. Test one motor at low duty; confirm driver truth table and `MOTOR_INVERT_DIRECTION`; verify pins in `PIN_MOTOR_PWM` support 20 kHz (Teensy timer groups) |
| Encoders always `encoder_valid_mask: 0` / no `/wheel/odometry` | `ENCODER_COUNTS_PER_WHEEL_REV` 0 or pins −1 or no interrupts | Configure per-wheel CPR (including gear ratio and x4) and interrupt-capable pins; check A/B wiring and pull-ups; verify `ENCODER_INVERT_DIRECTION` gives +RPM forward. No fake odometry is generated by design |
| Odometry drifts/turns wrong | Wrong wheel radius, track width, skid scale, encoder polarity, or CPR | Measure radius under load; calibrate `skid_steer_track_scale` with 360° spins; verify each wheel RPM sign; lower speed for calibration |
| `/motor/faults` shows `INVALID_COMMAND` | Motor controller sent out-of-range RPM/duty or firmware limit lower than config | Check `MOTOR_TARGET_RPM_LIMIT`, `MOTOR_MAX_DUTY_PERMILLE`, `motors.yaml` limits; firmware validates before accepting |
| ESP32 pumps stay OFF | `PUMP_RELAY_PINS` −1, relay polarity wrong, safety gate, E-stop latched, `configured_mask` 0 | Check `/science/pump_status` (`configured_mask`, `esp32_state`, `on_mask`), `/rover/emergency_stop`; fill pins/polarity; verify relay board active level. Boot/BOOT_SAFE/latched states reject pump commands by design |
| Pump relay clicks but pump does not run | Relay contact/power side wiring, pump supply, fuse, flyback, pump prime | Measure contact voltage with pump disconnected; check pump supply and fuse; see electrical isolation guidance |
| Servo does not move | Pin unconfigured, angle outside configured limits, pulse range wrong, servo power/BEC | `pump_status`/`servo_status` `fault_mask`, `attached_mask`, target/position; check `/science/pump_status` and servo status; adjust `SERVO_MIN/MAX_DEG`, presets, pulse range, BEC |
| Servo jitters/resets ESP32 | Servo power from ESP32 regulator / missing bulk capacitor / ground | Separate 5–6 V BEC, star ground, bulk capacitor |
| ESP32 `WATCHDOG_LATCHED` | Bridge stopped/busy/wrong port; no valid heartbeat for 500 ms | Check bridge log and port; reset via confirmed rover reset flow |
| `0xAA 0x55` frames seen but CRC errors | Wrong protocol version, partial/garbage bytes, two writers, C++/Python mismatch | Use shipped protocol v1 on both sides; run host protocol tests; check `consecutive_errors`; only one bridge process |

## 4. Teleop, dashboard, science

| Symptom | Likely cause | Diagnosis / fix |
|---|---|---|
| Teleop UI shows all links `NO`, E-stop `UNKNOWN` | Rover not reachable via DDS, discovery server down, wrong profile | Fix network/discovery first; check `ros2 topic echo --once /rover/status vishwa_interfaces/msg/RoverStatus` from the base env. Teleop intentionally inhibits motion when E-stop state is unknown |
| Pygame window does not open; teleop falls back to terminal | `python3-pygame` missing or no display | Install pygame (`apt install python3-pygame`), run in graphical session; or use terminal fallback (`backend:=terminal`) accepting its deadman-pulse limitations |
| Terminal backend movement feels intermittent | TTY has no key-up; pulses expire after 0.45 s | Hold/tap-repeat movement key; use Pygame for real deadman; do not increase pulse excessively |
| Space appears to reverse/continue motion | Old teleop `tap()` bug with named key `space` | Fixed; rebuild `vishwa_teleop`; verify `test_terminal_named_keys_space_and_escape` |
| Pump key ignored | Startup grace (1.5 s), E-stop unknown/active, stale pump feedback, ESP32 link down, rover not motion-allowed, science gate message | Read teleop STATUS line; wait for READY and pump feedback; check `/science/pump_status` |
| Pump toggle needs two presses / seems inverted | State is resolved from latest ESP32 feedback; delayed feedback means repeated ON | Wait for feedback (`PUMPS` line shows ON/OFF before next toggle); never assume local state |
| `F` all pumps OFF ignored | E-stop active/unknown or rover not motion-allowed | If E-stop is active, rover is already switching pumps OFF; fix/reset E-stop. After reset, F works when READY |
| `R` does nothing | First R arms confirmation; second must be within 3 s (terminal: after 0.8 s repeat guard); E-stop active or service unavailable | Press R again within window after reading STATUS; fix E-stop/service |
| Science reset refused | `confirm=false`, E-stop latched/active, stale ESP32 feedback, safety gate not allowing | Response message states reason; reset rover E-stop first; check ESP32 link |
| `/science/servo_command` accepted in UI but no motion | Direct angle outside limits, presets not configured, ESP32 in latch/BOOT_SAFE, safety gate | Check science_controller/bridge logs; validate limits vs firmware presets |
| Camera windows never open | Camera status UNREACHABLE / wrong RTSP path / no display / backend unavailable | `ros2 topic echo --once /camera/front/status ...`; `camera_viewer` logs backend and waits; fix reachability/path/credentials; run with `-p backend:=ffplay` and inspect logs |
| `ffplay` exits immediately | Wrong RTSP path/credentials, codec/transport mismatch, camera stream limit reached | Test with `camera_benchmark.sh`; set credentials env; try `rtsp_transport: udp`; check camera allows second connection (rover only probes TCP, base decodes one stream) |
| Video laggy though link is good | ffplay/decoder buffering, bitrate too high, CPU | Keep `-fflags nobuffer -flags low_delay -framedrop`; lower bitrate/resolution; TCP interleaved adds small overhead vs UDP; check CPU with `top`/`pidstat` |
| Dashboard TUI corrupted by logs | TUI in same terminal as launch output | In TUI mode dashboard suppresses logs; run dashboard in its own terminal and base launch elsewhere. In base launch dashboard uses event-log mode to avoid teleop TUI |
| Dashboard shows `OFFLINE / STALE` | No `/rover/status` for >1.5 s | Network/discovery or rover robot_state crashed; check rover logs |

## 4b. Gamepad / joystick teleop

| Symptom | Likely cause | Diagnosis / fix |
|---|---|---|
| `enable_teleop and enable_joystick are both true` launch error | Both teleop nodes would publish `/cmd_vel` | Use `enable_teleop:=false enable_joystick:=true`; keyboard is the default |
| UI shows `JOYSTICK WAITING ...` | Wrong `device` path, controller unplugged, or permission denied | `ls -l /dev/input/by-id/*joystick /dev/input/js*`; check the node warning; update `device`/`device_fallback` in `joystick.yaml`; ensure read permission (add user to `input` group if needed) |
| Joystick opens but buttons/axes do nothing or wrong action | Different gamepad mapping | Read the actual axis/button map via `JSIOCGAXMAP`/`JSIOCGBTNMAP` or evdev capabilities and update `config/joystick.yaml`; the defaults are specifically for the connected Kzly Gamepad (`0079:181c`) |
| Deadman LB held but rover will not move | Deadman was never released after startup/stop/E-stop/reconnect; or sticks centered; or rover safety gate blocks | Release LB and press again; check UI `MOTION` line; check rover `READY`/`motion_allowed`. This lockout is intentional safety behaviour |
| Rover moves backward when stick pushed up | Throttle axis direction differs | Flip `axis_throttle_invert` in `joystick.yaml` (default `true` gives up = forward for raw Linux axis 1) |
| Rover turns opposite to expected | Steering axis direction differs | Flip `axis_steer_invert` (default `true` gives right = clockwise/negative yaw for raw axis 2) |
| Left stick horizontal does nothing | By design | Steering is right stick X (axis 2). Set `axis_steer: 0` only if you deliberately want left-stick steering |
| Pressing B did not stop instantly | UI/B not received by host or node inhibited locally? | B is unconditional on press once the event reaches the node. Even if the E-stop request cannot reach the rover, the node inhibits locally; movement zero is published at 20 Hz. Check USB connection/cable and node log; use physical E-stop for guaranteed stop |
| Start button single press does nothing | It only arms confirmation | Press Start a second time within 3 s; UI STATUS shows the pending prompt |
| D-pad changes selection but no servo moves | Selection is base-side only | Press X to send the selected servo/preset command; ensure rover science gate is open |
| RB + D-pad changes servo selection instead of pumps | RB not held or wrong modifier button | Hold button 7 (RB) while pressing D-pad; verify button numbering for your controller. RB + D-pad must not be held from startup initial events (initial events never trigger actions) |
| Pump key ignored | Startup grace (1.5 s after joystick open), stale pump feedback, E-stop active, ESP32 link down, or rover not motion-allowed | Read UI STATUS/SCIENCE line; wait for READY and pump feedback; start grace resets on every joystick reconnect |
| Unplugging joystick latches rover E-stop | Intentional | Zero velocity + E-stop request is sent on unexpected disconnect after a successful connection; restart/reconnect and use confirmed `/rover/reset_emergency_stop`, then release/re-press LB |

## 5. Battery / diagnostics

| Symptom | Likely cause | Fix |
|---|---|---|
| `/battery/status` topic absent | `battery_enabled: false` (default) | Expected. Enable only with a real sysfs battery/UPS device |
| Launch validator: `battery_enabled=true but ... voltage_now does not exist` | Wrong sysfs path or no such device | `ls /sys/class/power_supply/`; set correct `battery_sysfs_path`; enable only for real hardware |
| Rover diagnostics `network_interface ... not found` | `diagnostics.yaml` interface placeholder differs from actual name | `ip -brief link`; set actual interface name |
| Base `ping` diagnostics unreachable | Wrong interface/gateway, radio not associated, IP mismatch | `network_check.sh base`; fix network first |

## 6. Useful collection commands for a bug report

```bash
# rover
source ~/vishwa_rover_ws/env.sh
ip -brief addr; cat ~/.ros/vishwa_discovery.log | tail -20
ros2 node list; ros2 topic echo --once /rover/status vishwa_interfaces/msg/RoverStatus
ros2 topic echo --once /rover/safety_state vishwa_interfaces/msg/SafetyState
ros2 topic echo --once /motor/status vishwa_interfaces/msg/MotorStatus
ros2 topic echo --once /science/pump_status vishwa_interfaces/msg/SciencePumpStatus
tail -80 ~/.ros/log/latest/launch.log 2>/dev/null || true
# base
source ~/vishwa_base_ws/env.sh
ros2 topic echo --once /rover/status vishwa_interfaces/msg/RoverStatus
ros2 topic echo --once /base/diagnostics diagnostic_msgs/msg/DiagnosticArray
ls -l /dev/input/by-id/*joystick /dev/input/js*   # joystick troubleshooting
```
Include hardware model/revision, config changes, firmware `config.h` selections (not credentials), and whether `allow_unverified_config` was used.
