# Gamepad / Joystick Teleoperation

The base station includes a wired gamepad/joystick node, `vishwa_teleop/joystick_node.py`, using the Linux joystick API (`/dev/input/js*`) with **no extra Python packages**. It publishes the same topics as keyboard teleop (`/cmd_vel`, `/base/heartbeat`, science commands, `/safety/emergency_stop_request`) and follows the same deadman, feedback-only pump, confirmation and E-stop rules.

## 1. Connected controller

Detected on the base station:

| Item | Value |
|---|---|
| Name | `Kzly Gamepad` |
| USB ID | `0079:181c` (DragonRise Inc. Gamepad) |
| Stable device path | `/dev/input/by-id/usb-Kzly_Gamepad-joystick` |
| Fallback path | `/dev/input/js0` |
| Axes / buttons | 8 / 15 |
| Linux joystick axes | 0 left X, 1 left Y, 2 right X, 3 right Y, 4 gas, 5 brake, 6 D-pad X, 7 D-pad Y |
| Linux joystick buttons | 0 A, 1 B, 2 C, 3 X, 4 Y, 5 Z, 6 LB, 7 RB, 8 L2, 9 R2, 10 Select, 11 Start, 12 Mode, 13 L3, 14 R3 |

These indices were read from the actual device via joystick ioctls (`JSIOCGAXMAP`/`JSIOCGNAME`, evdev capability bits) and are the defaults in `config/joystick.yaml`. No button or axis is assumed for an unknown controller: if you connect a different gamepad, update `config/joystick.yaml` and verify in the terminal UI.

## 2. Running joystick teleoperation (instead of keyboard teleop)

Only **one** teleoperation node may publish `/cmd_vel` and `/base/heartbeat` at a time. The base launch rejects `enable_joystick:=true` together with the default `enable_teleop:=true`.

```bash
source ~/vishwa_base_ws/env.sh

# Option A – base launch with joystick instead of keyboard:
~/vishwa_base_ws/scripts/base_start.sh enable_teleop:=false enable_joystick:=true
# equivalent to: ros2 launch vishwa_base_bringup base.launch.py enable_teleop:=false enable_joystick:=true

# Option B – run only the joystick node in a terminal (rover already running):
ros2 run vishwa_teleop joystick_node --ros-args \
  --params-file ~/vishwa_base_ws/install/vishwa_base_bringup/share/vishwa_base_bringup/config/joystick.yaml
```

The joystick node renders the live ANSI terminal UI in the controlling terminal (same style as keyboard teleop). For the separate read-only full-screen dashboard use `ros2 run vishwa_dashboard dashboard_node --ros-args -p tui:=true`.

## 3. Default mapping (Kzly Gamepad)

| Control | Function | Behaviour / safety |
|---|---|---|
| **LB** (button 6, hold) | **Deadman enable** | Rover moves only while LB is physically held. Release → zero velocity on the next 20 Hz command. After start/stop/E-stop/reconnect, LB must be **released once and pressed again**; a deadman held while the node opens does not arm. |
| **Left stick Y** (axis 1, up/down) | Forward / reverse | Analog: up = forward, down = reverse. Centered → 0. 8 % deadzone, 30 % cubic expo shaping. |
| **Right stick X** (axis 2, left/right) | Turn left / right | Analog: right = clockwise/right turn, left = counter-clockwise/left turn. Centered → 0. Same shaping. |
| **A** (button 0) | Stop motion immediately | Like `SPACE`: clears speed immediately; LB must be released and pressed again before motion can resume. Works unconditionally. |
| **B** (button 1) | **E-STOP latch request** | Unconditional, even if RB is held. Publishes `/safety/emergency_stop_request{engage:true, source:"base_joystick"}`; rover latches, bridges send E-stop to Teensy/ESP32. Motion/science inhibited immediately. Even if the request cannot reach the rover, the local joystick stays inhibited. Recovery requires the confirmed `/rover/reset_emergency_stop` service. |
| **Y** (button 4) or **Select** (button 10) | All pumps OFF | Sends `ALL_OFF`; allowed without pump feedback, blocked if E-stop is active or rover science gate is closed. Unconditional with respect to RB. |
| **Start** (button 11) ×2 within 3 s | Science safe-state reset | First press arms confirmation (shown in UI); second press calls `/science/reset_safe_state{confirm:true}`. It does not clear a rover E-stop. |
| **D-pad Left/Right** (axes 6) | Select servo 1 / 2 / 3 | Cycles selection: right 1→2→3→1, left 1→3→2→1. Base-side selection only; sends no command and does not move the rover. |
| **D-pad Up/Down** (axes 7) | Select servo preset 1 / 2 / 3 | Cycles the pending preset: up 1→2→3→1, down 1→3→2→1. Shown in UI. |
| **X** (button 3) | Apply selected servo preset | Sends `ScienceServoCommand{servo_id: selected, command: preset}`; subject to E-stop and rover science gate. |
| **RB** (button 7) + **D-pad Left / Right / Up / Down** | Toggle Pump 1 / 2 / 3 / 4 | `pump_dpad_pumps: [1, 2, 3, 4]`. With RB held, D-pad no longer changes the servo selection. |
| **RB** + **C** (button 2) | Toggle Pump 5 | `pump_toggle_buttons: [2]`, `pump_toggle_ids: [5]`. C without RB is unassigned. |
| **Ctrl-C / SIGTERM** | Stop and exit | Publishes 3× zero `/cmd_vel`, then an E-stop request; heartbeat stops. |

Unused on the default mapping: left stick X (axis 0), right stick Y (axis 3), trigger axes 4/5, Z button 5, L2/R2 (8/9), Mode (12), L3/R3 (13/14). They remain available for remapping in YAML.

### Analog speed

`max_linear_speed_mps: 0.45`, `max_angular_speed_radps: 0.70`, deadzone `0.08`, expo `0.30`. Shaping: `shaped = (1-expo)*s + expo*s³` where `s = (|x|-deadzone)/(1-deadzone)`; deadzone region → 0. Small stick deflections therefore give slow speed naturally; there is no separate slow-mode button. Keep maximum speeds at or below rover `motor_controller` limits (`motors.yaml` initial 0.50 m/s, 0.80 rad/s).

## 4. Safety behaviour

1. **Deadman:** motion is zero unless LB is held **and** all configured deadman buttons have been observed released since startup/stop/E-stop/reconnect. Stick deflection alone never moves the rover.
2. **A stop:** immediate zero; clears deadman readiness so releasing A alone cannot resume motion with a still-deflected stick.
3. **B E-stop:** unconditional and evaluated before RB combos. Local inhibition begins immediately; it is cleared only when the rover reports a latched E-stop (which then remains latched until explicit reset). Even with no rover connected, a pressed B leaves the node inhibited.
4. **Unknown/stale E-stop state from rover:** treated as active; motion and science commands are inhibited (identical to keyboard teleop).
5. **Pump toggles:** locked for `pump_startup_grace_s` (1.5 s) after each joystick open; require fresh `/science/pump_status`, ESP32 link OK, rover `motion_allowed`, and no E-stop. Desired ON/OFF is resolved from the feedback `on_mask` (currently ON → send OFF; OFF → send ON), never from an assumed local toggle.
6. **`Y`/`Select` all-off:** does not need pump feedback, but is refused if the rover science gate blocks commands; if E-stop is active, pumps are already being forced OFF.
7. **Start ×2 reset:** explicit two-press confirmation within 3 s; refused/cleared when E-stop is active.
8. **Boot/initial events:** events flagged `JS_EVENT_INIT` only synchronize state. They never trigger B, Start, X, Y or pump toggles, and a D-pad held during startup does not fire a pump/selection action.
9. **Controller disconnect:** if a previously connected joystick disappears, the node publishes zero velocity, immediately requests E-stop (`reason: Joystick disconnected...`), enters local inhibition, and retries the device every second. After reconnecting, the rover remains latched until a confirmed reset and the deadman is released/re-pressed. A joystick absent at node startup simply waits (heartbeat state DEGRADED, zero commands, no motion/science possible).
10. **Termination:** Ctrl-C/SIGTERM runs the zero-velocity + E-stop request shutdown sequence. The rover also independently latches on heartbeat loss.

Science pumps/servos still pass through `science_controller` validation and `esp32_bridge` safety gating; the joystick node is not the only enforcement point.

## 5. Configuration (`config/joystick.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `device` / `device_fallback` | by-id Kzly path / `/dev/input/js0` | Stable device path, then fallback |
| `reconnect_interval_s` | 1.0 | Retry period when device absent |
| `command_rate_hz`, `heartbeat_rate_hz`, `ui_rate_hz` | 20, 10, 10 | Publish / UI rates |
| `max_linear_speed_mps`, `max_angular_speed_radps` | 0.45, 0.70 | Full-deflection speeds |
| `axis_throttle`, `axis_steer` | 1, 2 | Linux joystick axis numbers |
| `axis_throttle_invert`, `axis_steer_invert` | true, true | Make stick-up = forward and stick-right = right turn for the raw Linux values |
| `stick_deadzone`, `stick_expo` | 0.08, 0.30 | Response shaping |
| `deadman_buttons` | `[6]` | Buttons where any held enables motion (all must have been released once) |
| `stop_button` | 0 (A) | Immediate stop, clears deadman readiness |
| `estop_button` | 1 (B) | Latched E-stop request, unconditional |
| `apply_servo_button` | 3 (X) | Apply pending servo/preset selection |
| `all_pumps_off_buttons` | `[4, 10]` (Y, Select) | All pumps OFF |
| `reset_science_button` | 11 (Start) | Double press = science reset |
| `science_modifier_button` | 7 (RB) | Held for pump toggles |
| `dpad_axis_x`, `dpad_axis_y`, `dpad_threshold` | 6, 7, 0.50 | Hat axes and press threshold |
| `pump_dpad_pumps` | `[1, 2, 3, 4]` | RB + left/right/up/down pump ids (0 disables) |
| `pump_toggle_buttons`, `pump_toggle_ids` | `[2]`, `[5]` | RB + button ↔ pump id pairs |
| `pump_startup_grace_s` | 1.5 | Pump lock after joystick open |
| `pump_feedback_timeout_s`, `rover_status_timeout_s`, `estop_message_timeout_s` | 1.0, 0.8, 1.2 | Freshness gates |
| `reset_confirm_window_s` | 3.0 | Start ×2 confirmation window |

Button/axis collisions and invalid ranges are rejected by `joystick_node` and by the base configuration validator before launch.

## 6. Commissioning and calibration

1. **Wheels raised / motor power limited.** Start the rover and base stack with joystick teleop, confirm the UI shows `JOYSTICK CONNECTED 'Kzly Gamepad'`.
2. Hold **LB** and push left stick up slightly: UI shows `MOTION DEADMAN HELD`, `throttle +`, linear positive; wheels should drive forward slowly. If reversed, set `axis_throttle_invert: false`.
3. Push right stick right: angular should be negative (clockwise). If reversed, toggle `axis_steer_invert`.
4. Release LB: command returns to zero immediately; release sticks and verify no creep. Press A while holding LB: zero and deadman lock; release LB, release A, press LB again to resume.
5. Press B: UI shows E-stop requested/inhibited; rover latches; reset with confirmed service. Verify pumps/servos go safe and camera stays independent.
6. Verify D-pad selects servo/preset and X applies; verify RB + D-pad / RB + C pump toggles against `/science/pump_status` feedback; test Y/Select all-off; test Start ×2 with pumps on.
7. Unplug the joystick USB while the node is idle: zero velocity + E-stop request; replug and confirm reconnection, then confirmed reset + deadman release/repress.

## 7. Permissions and troubleshooting

- On the checked machine the console user can read `/dev/input/js0` via the seat/uaccess ACL. If another machine denies access, add the user to the `input` group (`sudo usermod -aG input $USER`, re-login) or add a udev rule granting read access to the gamepad.
- `Joystick not available (...)`: check `ls -l /dev/input/by-id/*joystick /dev/input/js*`, `cat /sys/class/input/input*/name`. If the controller enumerates under a different by-id name, update `device` in `joystick.yaml`; the `/dev/input/js0` fallback is also tried.
- Wrong axis/button behaviour on a different controller: read its capabilities (`/sys/class/input/inputN/capabilities/{abs,key}`, `JSIOCGAXMAP`, `JSIOCGBTNMAP`) and update YAML. Do not guess mappings.
- `enable_teleop and enable_joystick are both true`: pass `enable_teleop:=false` when enabling joystick.
- No horizontal motion from left stick X: by design; steering is on right stick X. Reassign `axis_steer` if desired.
- Start button single press does nothing visible: it only arms confirmation; press it again within `reset_confirm_window_s`.
