# VISHWA Rover – Distributed ROS 2 Humble Workspace

Complete base-station and rover software stack for the VISHWA six-wheel skid-steer rover with a three-servo / five-pump science module, operated from a single base-station keyboard over a Ubiquiti AirMAX Layer-2 wireless bridge.

> **Hardware status:** no physical rover hardware was available during development. Firmware is boot-safe by default (`UnassignedMotorDriver`, servo/relay pins `-1`), and launch files refuse to start until placeholders in `config/metadata.yaml`, YAML configs and firmware `config.h` are verified. See [HARDWARE_CONNECTIONS.md](vishwa_rover_ws/docs/HARDWARE_CONNECTIONS.md).

## Repository layout

| Path | Contents |
|---|---|
| `vishwa_rover_ws/` | Rover ROS 2 workspace, Teensy 4.1 + ESP32 firmware, no-hardware integration simulation, full docs |
| `vishwa_base_ws/` | Base-station ROS 2 workspace (teleop, dashboard, RTSP viewer, diagnostics) and a copy of the docs |
| `vishwa_rover_ws/src/` | 11 ROS 2 packages: interfaces, common, rover bringup, motor controller, Teensy bridge, science controller, ESP32 bridge, robot state, safety, camera bridge, diagnostics |
| `vishwa_base_ws/src/` | 7 ROS 2 packages: interfaces, common, teleop, base bringup, camera viewer, dashboard, diagnostics |
| `vishwa_rover_ws/firmware/teensy_drive/` | Non-blocking Teensy 4.1 six-motor firmware with motor-driver HAL and host protocol tests |
| `vishwa_rover_ws/firmware/esp32_science/` | Non-blocking ESP32 three-servo/five-relay firmware |
| `vishwa_rover_ws/tests/` | `integration_sim.py` + `run_integration_sim.sh` (PTY fake Teensy/ESP32, both launches, Discovery Server, 21 checks) |
| `vishwa_rover_ws/docs/` | Start at [README.md](vishwa_rover_ws/docs/README.md) |

On the deployment machines, workspaces live at `~/vishwa_rover_ws` (Raspberry Pi 4) and `~/vishwa_base_ws` (Ubuntu laptop). In this repository they are sibling directories under the project root; after cloning, symlink them to `~/vishwa_rover_ws` and `~/vishwa_base_ws` or use the path `vishwa_rover_ws/scripts/...` directly.

## Build and test from a clone

```bash
source /opt/ros/humble/setup.bash
cd vishwa_rover_ws && ./scripts/build_workspaces.sh && ./scripts/run_tests.sh
cd ../vishwa_base_ws && ./scripts/build_workspaces.sh && ./scripts/run_tests.sh
# No-hardware end-to-end simulation (needs both workspaces built; free UDP 11811):
../vishwa_rover_ws/tests/run_integration_sim.sh
```

Validated on Ubuntu 22.04 / ROS 2 Humble / Fast DDS 2.6.12:

- clean `colcon build --symlink-install` rover (11 packages) and base (7 packages): PASS
- rover `colcon test`: `106 tests, 0 errors, 0 failures`
- base `colcon test`: `67 tests, 0 errors, 0 failures`
- Teensy/ESP32 host protocol tests (`g++ -Wall -Wextra -Werror`): PASS
- Teensy firmware compile (`teensy:avr:teensy41`, core 1.62.0): PASS
- ESP32 firmware compile (`esp32:esp32:esp32`, core 3.3.5): PASS
- Fast DDS XML load + Discovery Server pub/sub: PASS
- Rover/base launch smoke and start/shutdown scripts: PASS
- End-to-end fake-device integration simulation: PASS (21 checks)

Real motors, pumps, servos, cameras, radios and physical E-stop are **not tested**; hardware-in-the-loop procedures are in [TESTING_GUIDE.md](vishwa_rover_ws/docs/TESTING_GUIDE.md).

## Key safety behaviour

- Keyboard deadman / SPACE / focus-loss zero velocity and heartbeat; exit publishes zero velocity + E-stop request.
- Rover `safety_manager` independently latches E-stop on base heartbeat loss, stale Teensy/ESP32/motor-controller telemetry, firmware fault states, or explicit E-stop requests.
- Teensy stops motors on 150 ms command timeout / 250 ms link watchdog and latches; ESP32 switches pumps OFF after a 500 ms link timeout and on every E-stop.
- Pumps are OFF at boot, after communication loss and after reset; toggles in teleop are resolved only from ESP32 feedback.
- Recovery requires an explicit confirmed reset (`/rover/reset_emergency_stop`, `confirm=true`); a physical NC E-stop must be hard-wired into the motor-driver enable/power circuit.

## Documentation

- [Project README and documentation index](vishwa_rover_ws/docs/README.md)
- [Architecture and topic/QoS tables](vishwa_rover_ws/docs/ARCHITECTURE.md)
- [Network plan and Fast DDS Optimization](vishwa_rover_ws/docs/NETWORK_CONFIGURATION.md)
- [Hardware connections and configuration checklist](vishwa_rover_ws/docs/HARDWARE_CONNECTIONS.md)
- [Serial protocol](vishwa_rover_ws/docs/SERIAL_PROTOCOL.md)
- [Keyboard mapping](vishwa_rover_ws/docs/KEYBOARD_MAPPING.md)
- [Safety and failsafe design](vishwa_rover_ws/docs/SAFETY_AND_FAILSAFE.md)
- [Installation guide](vishwa_rover_ws/docs/INSTALLATION_GUIDE.md)
- [Camera streaming and benchmarks](vishwa_rover_ws/docs/camera_streaming.md)
- [Testing guide](vishwa_rover_ws/docs/TESTING_GUIDE.md)
- [Troubleshooting](vishwa_rover_ws/docs/TROUBLESHOOTING.md)
- [Development and verification log](vishwa_rover_ws/docs/DEVELOPMENT_LOG.md)
