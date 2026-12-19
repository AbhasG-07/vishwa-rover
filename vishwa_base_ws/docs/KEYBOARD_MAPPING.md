# Keyboard Mapping and Teleoperation Behaviour

The keyboard node runs only on the base station (`vishwa_teleop`, node `teleop_node`). It publishes `geometry_msgs/Twist` on `/cmd_vel`, `/base/heartbeat`, science commands, and a latched E-stop request on exit.

> For the connected gamepad controller see [GAMEPAD_MAPPING.md](GAMEPAD_MAPPING.md). Run **either** keyboard teleop **or** joystick teleop, never both: both publish `/cmd_vel` and `/base/heartbeat`. With `base.launch.py`, use `enable_teleop:=false enable_joystick:=true` for joystick mode.

## 1. Complete key map (defaults, configurable in `config/teleop.yaml`)

| Key | Mode | Function | Published / action |
|---|---|---|---|
| `W` | hold or repeat | Forward | `/cmd_vel.linear.x` positive |
| `S` | hold or repeat | Reverse | `/cmd_vel.linear.x` negative |
| `A` | hold or repeat | Turn left (CCW yaw while moving or in place) | `/cmd_vel.angular.z` positive |
| `D` | hold or repeat | Turn right (CW yaw) | `/cmd_vel.angular.z` negative |
| `Q` | hold or repeat | Rotate counter-clockwise in place | `/cmd_vel.angular.z` positive rotate speed |
| `E` | hold or repeat | Rotate clockwise in place | `/cmd_vel.angular.z` negative rotate speed |
| `SPACE` | press | Immediate stop: clears all movement keys/pulses and forces zero velocity | zero `/cmd_vel`; movement ignored until released (Pygame) / override window |
| `SHIFT` + movement | modifier | Slow mode | slow linear/angular/rotate speeds |
| `CTRL` + movement | modifier | Normal speed mode; overrides SHIFT if both are held | normal speeds |
| `1` `2` `3` | press | Servo 1 preset 1 / 2 / 3 | `/science/servo_command` |
| `4` `5` `6` | press | Servo 2 preset 1 / 2 / 3 | `/science/servo_command` |
| `7` `8` `9` | press | Servo 3 preset 1 / 2 / 3 | `/science/servo_command` |
| `Z` | press (toggle) | Pump 1 ON/OFF | `/science/pump_command` explicit ON or OFF resolved from latest ESP32 feedback |
| `X` | press (toggle) | Pump 2 ON/OFF | same |
| `C` | press (toggle) | Pump 3 ON/OFF | same |
| `V` | press (toggle) | Pump 4 ON/OFF | same |
| `B` | press (toggle) | Pump 5 ON/OFF | same |
| `F` | press | All pumps OFF (immediate de-energise request) | `/science/pump_command` `ALL_OFF` |
| `R` then `R` within 3 s | two presses | Reset science safe state (all pumps OFF, servos safe) after explicit confirmation | calls `/science/reset_safe_state` with `confirm=true` |
| `ESC` | press | Stop rover and exit teleoperation | zero `/cmd_vel`, E-stop request, heartbeat stops |

Movement combines: `W` + `D` = forward-right arc; `W` + `A` = forward-left arc; `S` + `A` = reverse-left arc. Opposite keys cancel (`W`+`S`, `A`+`D`, `Q`+`E`). Combined linear/angular values are clamped to the configured normal limits.

Defaults: normal 0.45 m/s / 0.70 rad/s; slow 0.18 m/s / 0.30 rad/s; rotate 0.70 rad/s, slow rotate 0.30 rad/s. Keep these at or below the rover `motor_controller` limits (initial 0.50 m/s, 0.80 rad/s) and tune on the real rover.

## 2. Backends (Pygame vs terminal fallback)

`backend: auto` in `teleop.yaml` chooses:

1. **Pygame window backend** when Python `pygame` is installed and a display (`DISPLAY`/`WAYLAND_DISPLAY`) exists. A small window captures the keyboard; the live status TUI is still rendered in the shell terminal. It provides true `KEYDOWN`/`KEYUP` events, real deadman release, global SHIFT/CTRL modifiers, window-focus-loss detection, and hold-to-drive. **Recommended.**
2. **Terminal fallback backend** when Pygame/display is unavailable but a controlling terminal exists. It needs no extra packages.

| Feature | Pygame backend | Terminal fallback |
|---|---|---|
| Key release detection | YES (`KEYUP`) | NO – TTY has no key-up events |
| Movement deadman | Key held = motion; release = zero on next 20 Hz publish | Each key press starts a deadman pulse (`terminal_pulse_s=0.45 s`), refreshed by key auto-repeat; pulse expiry = zero. Hold or tap-repeat a movement key, or tap two keys quickly to combine an arc. |
| SHIFT slow | Actual modifier key | Uppercase letter = slow (`W`), lowercase = normal (`w`) |
| CTRL normal | Actual modifier key (overrides SHIFT) | Normal speed is the default lowercase mode; standalone CTRL cannot be observed in a TTY |
| SPACE stop | Clears held keys; blocks movement until SPACE is released, then requires a fresh key press | Clears pulses; blocks movement (`terminal_stop_override_s=0.8 s`) so OS auto-repeat of SPACE cannot restart motion |
| Focus loss | `WINDOWFOCUSLOST`/deactivate ⇒ clear keys, publish zero | Not detectable (terminal focus is the TTY) |
| Pump/servo/R/ESC keys | One press per event | Debounced by requiring a quiet gap (`terminal_repeat_guard_s=0.8 s`) to suppress auto-repeat. A deliberate second press of the same non-movement key must wait ~0.8 s. |
| Exit | `ESC` or close window | `ESC` |

Terminal fallback is a safety-oriented degraded mode; use Pygame for normal operation if at all possible. In both backends the rover's own watchdogs are independent of the base UI.

## 3. Safety behaviour required by design and how it is met

1. **Deadman movement** – Pygame drives only while a movement key is held; terminal pulses expire after 0.45 s without repeat. `/cmd_vel` is published at 20 Hz at all times (zero when idle). Rover `motor_controller` stops immediately if `/cmd_vel` is older than 0.25 s; `safety_manager` additionally latches if `/base/heartbeat` (10 Hz) is older than 0.6 s.
2. **Release ⇒ zero** – Pygame `KEYUP` removes the key and the next 20 Hz command (within ≤50 ms) is zero; motor controller outputs zero immediately. Terminal pulse expiry produces zero at the next publish.
3. **Focus loss / node termination** – Focus loss clears keys and immediately publishes zero. Any exit path (ESC, window close, SIGINT/SIGTERM, backend failure after startup) runs `_shutdown_sequence`: three zero `/cmd_vel` publishes, then `/safety/emergency_stop_request {engage:true, source:"base_teleop"}`; the heartbeat stops. Rover then latches regardless of whether the request arrives.
4. **Onboard watchdog** – `safety_manager` + Teensy watchdog stop motors without any base message (`SAFETY_AND_FAILSAFE.md`).
5. **SPACE** – clears movement immediately and blocks stale re-activation; zero is published on the same loop.
6. **Pump state from feedback** – `TeleopCore` keeps `pump_on_mask` only from `/science/pump_status`. A toggle sends explicit ON if the latest feedback bit is 0, OFF if it is 1. Pressing the key twice before feedback arrives sends ON twice (idempotent), never an assumed OFF. Toggles are ignored if pump feedback is stale, ESP32 link is down, rover safety does not allow motion, or E-stop is active/unknown.
7. **Pump controls never interfere with movement** – science actions are queued separately; pressing any science key does not clear held movement keys.
8. **No hold required for pumps** – pump state persists on the ESP32 relay outputs until another command/timeout/E-stop.
9. **Configurable key map** – all lists in `teleop.yaml`: `keymap_forward`, `keymap_reverse`, `keymap_turn_left`, `keymap_turn_right`, `keymap_rotate_ccw`, `keymap_rotate_cw`, `keymap_stop`, `keymap_exit`, `keymap_pump_toggle` (exactly 5), `keymap_all_pumps_off`, `keymap_servo_presets` (exactly 9), `keymap_reset_science`. Key names are lower-case single characters or Pygame key names (`space`, `escape`). Collisions are rejected at startup by both the teleop node and config validator.
10. **Startup pump protection** – teleop publishes no pump ON commands at startup. Pump toggle keys are ignored for `pump_startup_grace_s` (default 1.5 s) after node start and until fresh pump feedback + rover readiness exist. `F` (all OFF) is still allowed whenever E-stop is not active.
11. **`F` all pumps OFF** – sends `SciencePumpCommand{action: ALL_OFF}`; does not require pump feedback (de-energising is always allowed), but is dropped in teleop if E-stop is active (the rover is already forcing pumps off) or the science gate says the rover cannot accept science commands.
12. **`R R` explicit confirmation** – first `R` arms a 3.0 s confirmation window and shows “Press R again to confirm science safe-state reset”; a second `R` within the window calls `/science/reset_safe_state` with `confirm=true`. It is refused by teleop if E-stop is active; the service itself re-checks confirmation, safety, E-stop and fresh ESP32 status. `R` does **not** clear a rover E-stop — use the confirmed `/rover/reset_emergency_stop` service.
13. **E-stop state unknown is unsafe** – until a fresh `/rover/emergency_stop` is received (and if it becomes stale), teleop treats E-stop as active, clears movement and blocks science commands.

## 4. Live terminal display

The teleop UI opens `/dev/tty` directly and uses the alternate screen, so it stays clean even when launch output is redirected. It refreshes at 10 Hz and shows:

- connection state: rover ONLINE/OFFLINE, rover state string, base heartbeat OK/NO, Teensy OK/NO, ESP32 OK/NO
- E-stop state (CLEAR / ACTIVE / LATCHED / UNKNOWN) with source and reason
- commanded `v` (m/s), `w` (rad/s), speed mode, and rover-reported command
- six motor speeds (RPM `[FL ML RL FR MR RR]`) from `/rover/status` (measured feedback, stale shown as n/a)
- three servo trajectory positions in degrees (explicitly labelled as ESP32 trajectory positions, not measured angles); preset numbers correspond to the 1–9 keys above
- five pump states from ESP32 feedback (`ON`, `OFF`, `N/C` = unconfigured, or `?` when stale)
- battery voltage/percentage when a real battery source is valid, otherwise “not available”
- science gate and last status/reset-confirmation message
- key help line and active backend

Dashboard alternative: `ros2 run vishwa_dashboard dashboard_node --ros-args -p tui:=true` in a second terminal, or the event log started by `base.launch.py`.

## 5. Exit and recovery workflow

1. Press `SPACE` or release movement keys to stop motion, or `ESC` to stop and exit teleoperation.
2. On exit/termination, teleop publishes zero velocity and an E-stop request. The rover latches `ESTOP_LATCHED`; `rover_start`/base dashboards show it.
3. Before moving again: release/clear the physical E-stop (if used), ensure the keyboard operator is ready, then call:

```bash
ros2 service call /rover/reset_emergency_stop vishwa_interfaces/srv/ResetEmergencyStop \
  "{confirm: true, requested_by: operator_name}"
```

4. Successful reset only clears the Pi latch after base heartbeat, Teensy, ESP32 and motor controller are all fresh; bridges send `RESET_FAULT`; Teensy requires a zero command to arm; pumps remain OFF.
5. If the service refuses, read the message (e.g. `not fresh: base heartbeat, Teensy telemetry`) and fix the reported link before retrying. Never bypass with direct topic injection except in a controlled simulation/test.
