# VISHWA Rover – Distributed ROS 2 Humble Workspace

Complete base-station and rover software stack for the VISHWA six-wheel skid-steer rover with a three-servo / five-pump science module, operated from a single base-station keyboard over a Ubiquiti AirMAX Layer-2 wireless bridge.

| Location | Purpose |
|---|---|
| `~/vishwa_base_ws` | Base station: keyboard teleop, live TUI/dashboard, RTSP camera viewer, link diagnostics |
| `~/vishwa_rover_ws` | Rover: six-motor controller, Teensy/ESP32 serial bridges, science controller, safety manager, robot state/odometry, diagnostics, cameras status, firmware, docs |

| Package (both workspaces) | Language | Role |
|---|---|---|
| `vishwa_interfaces` | ROS IDL | 15 messages + 2 services (identical copies) |
| `vishwa_common` | Python | Serial framing parser/encoder, QoS loader, camera YAML loader (identical copies) |
| `vishwa_base_bringup` | Python/CMake | `base.launch.py`, configs, Fast DDS profile, validation, start/shutdown scripts |
| `vishwa_teleop` | Python | Keyboard and gamepad/joystick teleop, deadman, pump/servo controls, live ANSI terminal UI |
| `vishwa_camera_viewer` | Python | RTSP viewer supervision (ffplay/GStreamer) + camera status monitoring |
| `vishwa_dashboard` | Python | Rover status, battery, motors, science, connection dashboard (event log or TUI) |
| `vishwa_diagnostics` (base) | Python | Ping latency/loss, rover heartbeat, ROS node graph, camera status diagnostics |
| `vishwa_rover_bringup` | Python/CMake | `rover.launch.py`, configs, Fast DDS profile, validation, start/shutdown scripts |
| `vishwa_motor_controller` | Python | Configurable six-wheel skid-steer kinematics, ramps, odometry, `/wheel/commands` |
| `vishwa_teensy_bridge` | Python | Framed CRC serial protocol to Teensy, feedback/status/fault translation |
| `vishwa_science_controller` | Python | Science validation/safety gating, resolved commands, confirm-gated reset service |
| `vishwa_esp32_bridge` | Python | Framed CRC serial protocol to ESP32, status translation |
| `vishwa_robot_state` | Python | `/rover/status` aggregation, `odom->base_link` TF, optional real sysfs battery |
| `vishwa_safety` | Python | Independent watchdogs, E-stop latch, reset policy, safety state |
| `vishwa_camera_bridge` | Python | RTSP/TCP reachability probes, `/camera/{front,rear}/status` (video never via DDS) |
| `vishwa_diagnostics` (rover) | Python | CPU, memory, thermal, disk, network interface, serial, safety/motor/science health |

Firmware lives in `~/vishwa_rover_ws/firmware` (`teensy_drive`, `esp32_science`) and complete documentation in `~/vishwa_rover_ws/docs`.

## Quick start (after hardware configuration is verified)

```bash
# Rover (Raspberry Pi)
source ~/vishwa_rover_ws/env.sh
~/vishwa_rover_ws/scripts/rover_start.sh

# Base station (Ubuntu 22.04 laptop)
source ~/vishwa_base_ws/env.sh
~/vishwa_base_ws/scripts/base_start.sh
# In another terminal, for the read-only full-screen dashboard:
ros2 run vishwa_dashboard dashboard_node --ros-args -p tui:=true
```

The shipped configuration is deliberately marked `UNVERIFIED_PLACEHOLDERS`. Both launch files refuse to start until the operator fills in the real geometry, limits, serial devices and camera RTSP paths, verifies them, and sets `config_status: VERIFIED` in `config/metadata.yaml`. For software/bench testing only:

```bash
ros2 launch vishwa_rover_bringup rover.launch.py allow_unverified_config:=true
ros2 launch vishwa_base_bringup base.launch.py allow_unverified_config:=true
```

## Key safety properties

- **Four independent layers:** keyboard deadman/E-stop request → rover safety manager watchdogs/latch → Teensy motor watchdog/PWM shutdown → ESP32 pump watchdog/relay OFF.
- **Wireless loss:** `/base/heartbeat` stops → rover safety manager latches E-stop locally without any base message → bridges assert hardware E-stop.
- **Serial loss Pi↔Teensy:** Teensy stops motors after command timeout (150 ms), then link watchdog (250 ms) and latches.
- **Serial loss Pi↔ESP32:** ESP32 switches all pumps OFF after 500 ms and moves servos to safe angles.
- **Recovery:** latched stops require the explicit confirm-gated service `ros2 service call /rover/reset_emergency_stop vishwa_interfaces/srv/ResetEmergencyStop "{confirm: true, requested_by: operator}"` (or the rover reset workflow); science reset is `R` then `R` again in teleop.
- **Physical E-stop:** wire a normally-closed mushroom E-stop in series with the motor-driver enable / power contactor; software cannot override it. Details in `docs/SAFETY_AND_FAILSAFE.md`.

## Validation actually performed on this machine

| Check | Result |
|---|---|
| `colcon build --symlink-install` rover workspace (11 packages) | PASS |
| `colcon build --symlink-install` base workspace (7 packages) | PASS |
| `colcon test` + `colcon test-result` base/rover unit tests | PASS (after fixes) |
| Teensy host protocol C++ tests (`g++ -Wall -Wextra -Werror`) | PASS |
| ESP32 host protocol C++ tests (`g++ -Wall -Wextra -Werror`) | PASS |
| Teensy firmware compile, `arduino-cli compile --fqbn teensy:avr:teensy41` (core 1.62.0) | PASS (FLASH 15732 B code) |
| ESP32 firmware compile, `arduino-cli compile --fqbn esp32:esp32:esp32` (core 3.3.5) | PASS (295367 B) |
| Fast DDS profile loaded by `fastdds discovery -x` and by ROS 2 rmw_fastrtps_cpp | PASS |
| Local Discovery Server pub/sub end-to-end | PASS |
| Rover + base launch smoke test (placeholders, all software nodes) | PASS after runtime fixes |
| `tests/run_integration_sim.sh` (fake Teensy/ESP32 PTYs, both launches, DDS): 21 checks | PASS |
| Real motors, pumps, servos, cameras, radios, battery | NOT TESTED – no hardware connected/available |

See `docs/TESTING_GUIDE.md` for the hardware-in-the-loop procedures still required.

## Documentation index

- [ARCHITECTURE.md](docs/ARCHITECTURE.md) – diagrams, node/package responsibilities, topic/QoS architecture, design decisions
- [HARDWARE_CONNECTIONS.md](docs/HARDWARE_CONNECTIONS.md) – wiring/interface guidance, hardware-information checklist, placeholders
- [NETWORK_CONFIGURATION.md](docs/NETWORK_CONFIGURATION.md) – IP plan, Fast DDS Discovery Server XML, ports, firewall, radio QoS/traffic priority
- [SERIAL_PROTOCOL.md](docs/SERIAL_PROTOCOL.md) – exact wire format, CRC, payload layouts, Teensy and ESP32 state machines
- [KEYBOARD_MAPPING.md](docs/KEYBOARD_MAPPING.md) – complete key map, deadman, Pygame vs terminal differences
- [GAMEPAD_MAPPING.md](docs/GAMEPAD_MAPPING.md) – gamepad controls for the connected Kzly Gamepad, safety behaviour, calibration and YAML reference
- [SAFETY_AND_FAILSAFE.md](docs/SAFETY_AND_FAILSAFE.md) – layers, timeouts, latches, reset procedures, physical E-stop integration
- [INSTALLATION_GUIDE.md](docs/INSTALLATION_GUIDE.md) – OS/ROS/firmware installation, build, udev, environment, startup
- [TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) – symptom → diagnosis → fix
- [TESTING_GUIDE.md](docs/TESTING_GUIDE.md) – stages 1–7, unit/integration/HIL tests, CLI commands, expected outputs
- Camera profiles and streaming tests: `~/vishwa_rover_ws/docs/camera_streaming.md`
- [DEVELOPMENT_LOG.md](docs/DEVELOPMENT_LOG.md) – phase-by-phase files, decisions, checks and remaining hardware unknowns

## Important limitations / items requiring real hardware data

No hardware was connected while this workspace was produced. The following are intentionally **not fabricated**: motor driver model/interface and pins, encoder type/CPR/pins, motor/wheel geometry, servo pulse range/limits/presets, relay polarity/GPIO, battery chemistry/monitor, camera models/RTSP paths/credentials, radio management IP/gateway, base Ethernet interface name, Ubiquiti QoS capabilities. Every placeholder is listed in `docs/HARDWARE_CONNECTIONS.md` and marked `PLACEHOLDER` in the YAML/config.h files.
