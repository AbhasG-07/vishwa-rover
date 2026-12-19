# VISHWA Base Station Workspace (`~/vishwa_base_ws`)

ROS 2 Humble base-station workspace for keyboard teleoperation, monitoring, camera viewing and link diagnostics. Complete project documentation is in [`docs/`](docs/README.md) (a copy of the canonical `~/vishwa_rover_ws/docs`).

| Package | Contents |
|---|---|
| `src/vishwa_interfaces` | Same 15 messages + 2 services as rover (byte-identical via `scripts/sync_shared.sh`) |
| `src/vishwa_common` | Shared serial framing, QoS loader/YAML, camera config loader |
| `src/vishwa_teleop` | Keyboard teleop (`teleop_node`) and gamepad/joystick teleop (`joystick_node`), deadman, science controls, ANSI live UI |
| `src/vishwa_base_bringup` | `base.launch.py`, validated YAML configs, Fast DDS client profile, env/start/shutdown scripts |
| `src/vishwa_camera_viewer` | RTSP viewer supervision (`camera_viewer_node`) + camera status monitoring |
| `src/vishwa_dashboard` | Read-only status/battery/motor/science/link dashboard (event log or `--ros-args -p tui:=true`) |
| `src/vishwa_diagnostics` | ICMP latency/loss/jitter, rover heartbeat, camera status, ROS node graph diagnostics |

## Quick start

```bash
# On rover first: source ~/vishwa_rover_ws/env.sh && ~/vishwa_rover_ws/scripts/rover_start.sh
source ~/vishwa_base_ws/env.sh
~/vishwa_base_ws/scripts/build_workspaces.sh   # first time only
~/vishwa_base_ws/scripts/run_tests.sh          # first time / after changes
~/vishwa_base_ws/scripts/base_start.sh
# Optional second terminal, full-screen read-only dashboard:
ros2 run vishwa_dashboard dashboard_node --ros-args -p tui:=true
```

### Gamepad / joystick mode

The connected Kzly Gamepad (`0079:181c`, `/dev/input/by-id/usb-Kzly_Gamepad-joystick`, 8 axes / 15 buttons) is supported by `joystick_node`. Run it instead of keyboard teleop:

```bash
source ~/vishwa_base_ws/env.sh
~/vishwa_base_ws/scripts/base_start.sh enable_teleop:=false enable_joystick:=true
# or standalone:
ros2 run vishwa_teleop joystick_node --ros-args \
  --params-file ~/vishwa_base_ws/install/vishwa_base_bringup/share/vishwa_base_bringup/config/joystick.yaml
```

`base.launch.py` rejects enabling both `enable_teleop` and `enable_joystick` because both publish `/cmd_vel`. Default gamepad controls: hold **LB** (deadman), left stick Y forward/reverse, right stick X turn; **A** stop motion; **B** latched E-stop request; D-pad selects servo/preset and **X** applies it; **RB + D-pad** toggles pumps 1–4, **RB + C** toggles pump 5; **Y/Select** all pumps OFF; **Start ×2** science safe-state reset. Full details, YAML reference and calibration: [`docs/GAMEPAD_MAPPING.md`](docs/GAMEPAD_MAPPING.md).

Key mapping and behaviour: [`docs/KEYBOARD_MAPPING.md`](docs/KEYBOARD_MAPPING.md).

- `teleop.yaml` controls keymap, speeds, pump startup grace, timeouts. `teleop_node` is interactive (Pygame window preferred; terminal fallback). In `base_start.sh`, teleop output is the live terminal UI; dashboard/camera viewer/diagnostics logs go to launch log files.
- `cameras/front.yaml` and `cameras/rear.yaml` require actual RTSP paths and credentials via `VISHWA_CAM_FRONT_USER/PASSWORD`, `VISHWA_CAM_REAR_USER/PASSWORD`. The viewer opens each camera only after `/camera/<id>/status` reports ONLINE.
- `config/metadata.yaml` starts as `UNVERIFIED_PLACEHOLDERS`; `base.launch.py` refuses to start until paths/network/speeds are verified and set to `VERIFIED` (bench override: `allow_unverified_config:=true`).
- Network plan and Fast DDS Discovery Server client details: [`docs/NETWORK_CONFIGURATION.md`](docs/NETWORK_CONFIGURATION.md).
- `scripts/sync_shared.sh` (run on either workspace) copies canonical `vishwa_interfaces`/`vishwa_common` from rover to base and verifies identical content.
