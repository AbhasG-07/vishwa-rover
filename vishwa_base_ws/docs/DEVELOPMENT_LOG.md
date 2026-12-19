# Development and Verification Log

This log records the phased delivery, architectural decisions, checks run, and hardware information still missing. Only items listed as executed were actually run on the build machine (Ubuntu 22.04, ROS 2 Humble, no rover hardware connected).

## Phase 1 — Inspection, architecture, directory structure

- **Inspected:** no existing VISHWA repository; Ubuntu 22.04.5, ROS 2 Humble, `colcon`, Fast DDS 2.6.12, Python 3.10, ffmpeg/GStreamer, Teensy core 1.62.0, ESP32 core 3.3.5, no `/dev/ttyACM*`/`/dev/ttyUSB*` rover hardware attached. Installed Arduino cores were usable with `arduino-cli` 1.6.1 fetched to `/tmp` for validation.
- **Created:** `~/vishwa_base_ws`, `~/vishwa_rover_ws`, package directories, `docs/`, `firmware/`, `tests/`, `udev/`, scripts.
- **Decision:** two self-contained workspaces, canonical shared packages in rover synced to base; all hardware unknowns explicitly `PLACEHOLDER`; launch-time configuration gate.

## Phase 2 — Interfaces and shared configuration

- **Files:** `vishwa_interfaces/{msg,srv,CMakeLists.txt,package.xml}` (15 messages, 2 services), `vishwa_common/{protocol.py,qos.py,cameras.py,config/qos_profiles.yaml}` and tests.
- **Decision:** every ROS endpoint loads QoS from one YAML; framing/CRC lives in `vishwa_common` and is reused by both serial bridges; credential-bearing camera URLs are built from env vars, never YAML.
- **Checks:** interface generation/build in rover (PASS; CMake needed explicit `find_package(std_msgs/geometry_msgs)` and was fixed); shared packages synced and `diff -rq` identical.

## Phase 3 — Teensy 4.1 drive firmware

- **Files:** `firmware/teensy_drive/{teensy_drive.ino,config.h,serial_protocol.h,serial_protocol.cpp,motor_driver.h,motor_driver.cpp,encoder.h,encoder.cpp,test/test_protocol.cpp}`.
- **Decision:** host-testable framing/payload layer; `MotorDriver` HAL with default `UnassignedMotorDriver` (cannot energise unknown pins) and generic `PwmDirMotorDriver`; non-blocking loop, 200 Hz control, 20 Hz feedback; command timeout 150 ms separate from 250 ms link watchdog; boot-safe and latched states need zero command/RESET_FAULT; volatile ISR counters snapshotted with interrupts disabled.
- **Checks:** `g++ -std=c++17 -Wall -Wextra -Werror` host test PASS; `arduino-cli compile` Teensy 4.1 PASS (FLASH 15732 code bytes).
- **Missing hardware info:** driver type/model, PWM/DIR/EN/fault pins and polarity, PWM frequency limit, safe duty/RPM, motor inversion, encoder CPR/pins/type/polarity, optional E-stop input.

## Phase 4 — ESP32 science firmware

- **Files:** `firmware/esp32_science/{esp32_science.ino,config.h,serial_protocol.h,serial_protocol.cpp,servo_control.h,servo_control.cpp,pump_control.h,pump_control.cpp,test/test_protocol.cpp}`.
- **Decision:** LEDC-based non-blocking servo slew (no external servo library); relays inactive before `pinMode(OUTPUT)`; pumps never enabled at boot or reset; BOOT_SAFE/ACTIVE latches; 500 ms watchdog; all pumps OFF + servos safe on E-stop/loss.
- **Checks:** host protocol test PASS (`-Werror`); `arduino-cli compile` ESP32 Dev Module PASS (295367 B program, 21240 B RAM). Fixed `SERVO_COUNT`/`PUMP_COUNT` ambiguity between config and protocol namespaces.
- **Missing hardware info:** ESP32 board variant, servo GPIOs/limits/presets/safe angles/pulse range/speed, relay GPIOs/polarity, pump power/isolation design.

## Phase 5 — Rover ROS nodes and hardware bridges

- **Files:** `vishwa_motor_controller`, `vishwa_teensy_bridge`, `vishwa_esp32_bridge`, `vishwa_science_controller`, `vishwa_safety`, `vishwa_robot_state`, `vishwa_camera_bridge`, `vishwa_diagnostics` (rover) packages with pure-logic modules, nodes, tests.
- **Decisions:** safety gating at motor controller and bridges; odometry only from valid encoders; safety core pure/testable with reset grace; camera status only TCP probe; no fake battery/sensors; no video via DDS.
- **Checks:** builds and unit tests PASS (final: 106 colcon test entries, 0 failures; 94 pytest assertion tests). Bugs found by tests/runtime and fixed: `Frame.type` vs `msg_type`; struct pump status layout; `Node.publishers` name collision in camera_status; science_controller `_pump_state_time` typo; diagnostic level bytes handling in dashboard; safety reset grace added; startup latch message cleanup.
- **Missing hardware info:** geometry, speed/accel/duty limits, serial symlinks/VID:PID, battery/UPS sysfs, camera RTSP paths/credentials and network interface name.

## Phase 6 — Base station teleoperation and monitoring

- **Files:** `vishwa_teleop`, `vishwa_dashboard`, `vishwa_camera_viewer`, `vishwa_diagnostics` (base) with tests/configs.
- **Decisions:** Pygame preferred (true key-up/modifiers), terminal fallback uses deadman pulses/uppercase slow; pumps resolve toggles only from feedback; startup pump grace; `F` all-off; `R R` confirmed science reset; exit publishes zero then E-stop request and stops heartbeat; camera viewer spawns ffplay/GStreamer only when status ONLINE; dashboard event log vs TUI.
- **Checks:** builds/tests PASS (final base 67 colcon entries, 0 failures; 59 pytest assertions). PTY test of terminal teleop caught and fixed named-key bug (`space`→`s`, `escape`→`e`); named-key tests added. Tests cover collisions, deadman, startup lock, feedback-only toggle, E-stop blocking, reset window.
- **Missing hardware info:** display availability for Pygame, base interface/IP, camera credentials/paths.

## Phase 7 — Fast DDS and network optimization

- **Files:** `vishwa_*_bringup/config/network.yaml`, `dds/fastdds_profile.xml.in`, rendered `fastdds_rover.xml`/`fastdds_base.xml`, `scripts/render_fastdds_profile.py`, `setup_env.sh`, `NETWORK_CONFIGURATION.md`.
- **Decision:** Discovery Server on rover (unicast, no multicast discovery) over static initial peers; UDPv4-only custom transport whitelisted to local IP; ROS QoS from YAML; practical DSCP/video-shaping/radio guidance and firewall.
- **Checks:** XML schema/load errors fixed iteratively against Fast DDS 2.6.12 (`interfaceWhiteList/address`, RemoteServer locator list, QoS kind names, topic history/resource profiles); `fastdds discovery -x` loads with no XMLPARSER errors; local Discovery Server pub/echo PASS; rover+base launches communicate via local profiles.
- **Missing hardware info:** base Ethernet interface name, optional gateway, Ubiquiti management IPs/firmware/QoS behaviour.

## Phase 8 — Cameras, diagnostics, QoS

- **Files:** camera YAMLs (`config/cameras/front.yaml`, `rear.yaml`), camera status/viewer code, base diagnostics ping/node monitoring, `camera_streaming.md`, tools `camera_benchmark.sh`, `network_check.sh`.
- **Checks:** unit tests for camera config/URL masking, backend command construction, ping parser/rolling stats, system stats PASS; launch smoke shows `/camera/front/status`, `/camera/rear/status`, `/diagnostics` and `/base/diagnostics` flowing. Real streams not tested.
- **Missing hardware info:** camera models/RTSP paths/credentials, RTP port ranges, decode performance.

## Phase 9 — Bringup, scripts, tests, documentation

- **Files:** `rover.launch.py`, `base.launch.py`, config validators and tests, `rover_start.sh`, `rover_shutdown.sh`, `base_start.sh`, `base_shutdown.sh`, `env.sh`, workspace `scripts/`, `udev/99-vishwa.rules`, `tests/integration_sim.py`, `tests/run_integration_sim.sh`, all docs.
- **Checks/fixes:** launch refuses placeholder config (verified); launch with `allow_unverified_config:=true` runs; start scripts updated to `set -eo pipefail` (avoid `AMENT_TRACE_SETUP_FILES` nounset failure), launch via `env --default-signal` so background SIGINT works, discovery server launched via `fast-discovery-server` binary so shutdown releases UDP 11811. Start/shutdown tested for both workspaces with loopback profiles, zero leftover processes.
- **Integration simulation:** `tests/run_integration_sim.sh` PASS, 21 checks, rerun after final clean builds (fake Teensy/ESP32 PTYs, real launch files and protocols, motion/odometry, science, E-stop/reset, base-link-loss).

## Phase 10 — Final build and validation

- Clean-symlink builds PASS for rover (11 packages) and base (7 packages).
- `run_tests.sh` PASS both workspaces; firmware host tests PASS; `arduino-cli` compile PASS for both firmwares (with warnings).
- Integration simulation PASS.
- Shared packages verified identical.
- **Not executed:** any test involving real motors, encoders, motor drivers, servos, pumps, relays, cameras, radios, physical E-stop, or battery. Hardware-in-the-loop procedures remain in `TESTING_GUIDE.md` stages 3–7.

## Addendum — Gamepad/joystick teleoperation (connected Kzly Gamepad)

- **Hardware identified on the base machine:** Kzly Gamepad (DragonRise USB `0079:181c`), `/dev/input/js0` + `/dev/input/by-id/usb-Kzly_Gamepad-joystick`, 8 axes, 15 buttons. Axis map (ioctl): 0 left X, 1 left Y, 2 right X, 3 right Y, 4 gas, 5 brake, 6 D-pad X, 7 D-pad Y. Button map (ioctl): 0 A, 1 B, 2 C, 3 X, 4 Y, 5 Z, 6 LB, 7 RB, 8 L2, 9 R2, 10 Select, 11 Start, 12 Mode, 13 L3, 14 R3.
- **Files added:** `vishwa_teleop/{joystick_core.py,joystick_device.py,joystick_node.py}`, `vishwa_teleop/scripts/joystick_node`, `vishwa_teleop/test/{test_joystick_core.py,test_joystick_device.py}`, `vishwa_base_bringup/config/joystick.yaml`, `docs/GAMEPAD_MAPPING.md`; updated `vishwa_teleop/CMakeLists.txt`, `vishwa_base_bringup/{launch/base.launch.py,vishwa_base_bringup/config_validator.py,test/test_config_validator.py}`, base diagnostics expected-node defaults, docs.
- **Decision:** implement a Linux joystick API (`/dev/input/js*`) backend in pure Python (no new pip/apt dependency). Mutually exclusive `enable_teleop` / `enable_joystick` launch flags prevent two `/cmd_vel` publishers. LB is the hand-held deadman; A stops motion; B is an unconditional latched E-stop request (never shadowed by the RB science modifier); pumps toggle from ESP32 feedback; controller loss after a successful connection publishes zero and requests E-stop; initial `JS_EVENT_INIT` events never fire actions; deadman must be released once after boot/stop/E-stop/reconnect; Start twice confirms science reset; D-pad selects servo/preset (base-side only) and X applies it; RB + D-pad toggles pumps 1–4 and RB + C toggles pump 5; Y/Select is all pumps OFF.
- **Checks run:** `py_compile` for new modules PASS; 28 `joystick_core` + 4 `joystick_device` tests PASS; base suite now `Summary: 102 tests, 0 errors, 0 failures`; live `LinuxJoystick` open read 8 axes/15 buttons and 23 queued initial events with initial command (0,0) and no E-stop request; live `joystick_node` (loopback profile) logged `Opened joystick 'Kzly Gamepad' ...` and on SIGINT logged zero + E-stop request and exited cleanly with no leftover process.
- **Not automated / not executed:** physical stick/button actuation during an automated test (no human-in-the-loop input); real rover motion or pump/servo actuation from the gamepad; the commissioning sequence in `GAMEPAD_MAPPING.md` must be run with wheels raised/limited power before operational use.
