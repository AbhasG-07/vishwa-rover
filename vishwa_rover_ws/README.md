# VISHWA Rover Workspace (`~/vishwa_rover_ws`)

ROS 2 Humble onboard workspace, Teensy 4.1 and ESP32 firmware, simulation integration test and complete project documentation.

**Start with [`docs/README.md`](docs/README.md).**

| Path | Contents |
|---|---|
| `src/vishwa_interfaces` | 15 messages + 2 services (canonical copy, synced to base) |
| `src/vishwa_common` | Serial framing/CRC, QoS loader + `config/qos_profiles.yaml`, camera config loader |
| `src/vishwa_rover_bringup` | `rover.launch.py`, validated YAML configs, Fast DDS profile, env/start/shutdown scripts |
| `src/vishwa_motor_controller` | six-wheel skid-steer kinematics, ramps, `/wheel/commands`, encoder odometry |
| `src/vishwa_teensy_bridge` | USB serial bridge + `/motor/status`, `/motor/faults`, `/wheel/feedback` |
| `src/vishwa_science_controller` | science validation, safety gating, resolved commands, safe-state reset service |
| `src/vishwa_esp32_bridge` | USB serial bridge + servo/pump status |
| `src/vishwa_robot_state` | `/rover/status` aggregation, `odom->base_link` TF, optional real battery |
| `src/vishwa_safety` | watchdogs, latched E-stop, explicit reset service, safety state |
| `src/vishwa_camera_bridge` | camera RTSP TCP reachability status (no video via DDS) |
| `src/vishwa_diagnostics` | CPU/memory/temp/disk/network/serial/safety/motor diagnostics |
| `firmware/teensy_drive` | Teensy 4.1 six-motor firmware with HAL and host protocol test |
| `firmware/esp32_science` | ESP32 three-servo/five-pump firmware with host protocol test |
| `tests/integration_sim.py` + `run_integration_sim.sh` | no-hardware fake-PTY end-to-end simulation (21 checks) |
| `docs/` | README, ARCHITECTURE, NETWORK_CONFIGURATION, HARDWARE_CONNECTIONS, SERIAL_PROTOCOL, KEYBOARD_MAPPING, SAFETY_AND_FAILSAFE, INSTALLATION_GUIDE, TROUBLESHOOTING, TESTING_GUIDE, camera_streaming |
| `scripts/` | build, test, sync shared, start, shutdown, network check, camera benchmark |
| `env.sh` | source to enter the full rover ROS/DDS environment |

```bash
source ~/vishwa_rover_ws/env.sh
~/vishwa_rover_ws/scripts/build_workspaces.sh
~/vishwa_rover_ws/scripts/run_tests.sh
~/vishwa_rover_ws/tests/run_integration_sim.sh   # stop other port-11811 users first
~/vishwa_rover_ws/scripts/rover_start.sh          # requires VERIFIED configuration
```

The shipped configuration is `UNVERIFIED_PLACEHOLDERS`; motors/pumps are not configured in firmware `config.h` either. See `docs/HARDWARE_CONNECTIONS.md` for everything that must be measured/selected before real hardware operation.
