# Safety and Fail-safe Design

Safety is layered so every critical stop works without the layer above it. The rover is a competition vehicle: conservative stops and requiring explicit recovery take priority over uninterrupted motion.

## 1. Four independent layers

```mermaid
flowchart TB
  L1["Layer 1 – Base station teleop<br/>deadman keys, SPACE stop, focus/exit zero + E-stop request, heartbeat 10 Hz"]
  L2["Layer 2 – Raspberry Pi safety manager<br/>base heartbeat watchdog 0.6 s, command timeout 0.25 s, Teensy/ESP32/motor_controller freshness, E-stop latch, confirmed reset"]
  L3["Layer 3 – Teensy 4.1 firmware<br/>motor command timeout 150 ms, link watchdog 250 ms (validated frames only), PWM/DIR/EN off, driver fault inputs, E-stop latch"]
  L4["Layer 4 – ESP32 firmware<br/>link watchdog 500 ms, all pumps OFF, servos safe, safe boot, E-stop latch"]
  L1 -->|"wireless link may fail"| L2
  L2 -->|"USB serial may fail"| L3
  L2 -->|"USB serial may fail"| L4
  L2 -->|"motor_controller cmd timeout 0.25 s"| L1
```

### Layer 1 — Base station
| Mechanism | Behaviour | Where |
|---|---|---|
| Deadman | Motion only while movement key held (Pygame) or unexpired terminal pulse; else zero at 20 Hz | `TeleopCore.compute_command` |
| SPACE | Clears movement state; zero published on next loop; stale re-press blocked until key release/override expiry | `TeleopCore.press/tap` |
| Focus loss | Clears keys and immediately publishes zero | `TeleopCore.set_focus_lost` |
| Exit / termination | 3× zero `/cmd_vel`, then `/safety/emergency_stop_request{engage:true}`; heartbeat stops | `TeleopNode._shutdown_sequence` |
| Stale/unknown E-stop | Teleop treats unknown or stale (>1.2 s) `/rover/emergency_stop` as active: clears movement, blocks pump/servo keys | `_sync_context` |
| Science gating | Pump/servo commands ignored if E-stop active/unknown, rover status stale, ESP32 link down, or rover `motion_allowed` false | `_sync_context` |
| Pump safety | 1.5 s startup lock, feedback-only toggle resolution, `F` ALL_OFF | `TeleopCore` |

### Layer 2 — Raspberry Pi (`vishwa_safety` + gating in nodes)

`SafetyCore` (pure Python, 20 unit tests) receives monotonic event times and latches on:

| Trigger | Default timeout | Latch source |
|---|---|---|
| `/base/heartbeat` previously healthy then silent | 0.6 s | `base_link_loss` |
| Teensy status + feedback previously healthy then stale | 0.6 s each | `teensy_link_loss` |
| ESP32 pump/servo status previously healthy then stale | 1.0 s | `esp32_link_loss` |
| `/wheel/commands` from motor_controller previously flowing then stale | 0.5 s | `motor_controller_loss` |
| `/safety/emergency_stop_request{engage:true}` | immediate | request source (e.g. `base_teleop`) |
| `/motor/status.state` in {WATCHDOG_LATCHED, ESTOP_LATCHED, DRIVER_FAULT} | immediate | `teensy` |
| `/science/pump_status` `estop_latched` or `watchdog_latched` | immediate | `esp32` |

Important details:
- **Initial absence never latches by itself**, but `motion_allowed` stays false until base heartbeat, Teensy status+feedback, ESP32 status, and motor_controller are all fresh. On a fresh boot with missing hardware the rover is simply not drivable; once a link has been healthy, losing it latches.
- `motion_allowed = not latched AND hardware_ok AND base_ok`. `hardware_ok = teensy_link_ok AND esp32_link_ok (if required) AND motor_controller_ok`.
- `/rover/emergency_stop` (latched state) and `/rover/safety_state` are published reliable + `transient_local`; late-joining base/teleop receives the current latch.
- **Command timeout is separate from the latch:** `/cmd_vel` older than 0.25 s makes `motor_controller` output zero immediately but does not latch E-stop (a brief keyboard pause is not a fault). Base heartbeat loss is the wireless-loss latch.
- `motor_controller` forces zero wheel commands unless fresh safety state says `motion_allowed` and E-stop is not active; `teensy_bridge` independently zeroes commands unless the same conditions hold. Both fail safe if `/rover/safety_state` or `/rover/emergency_stop` is missing/stale.
- `esp32_bridge` forwards no servo/pump commands unless safety allows; while latched it sends `EMERGENCY_STOP` at 10 Hz; on latched→released transition it sends `RESET_FAULT + PUMP ALL_OFF + SERVO SAFE` once. It never queues commands while disconnected and never replays stale pump ON.
- **Reset grace:** after an explicit reset the Pi ignores previously-latched firmware fault states for `firmware_reset_grace_s=1.0 s` while the bridges deliver `RESET_FAULT`. If the firmware still reports a fault after grace (e.g. physical E-stop still pressed or driver fault present), the Pi re-latches immediately.

### Layer 3 — Teensy 4.1
- **Command timeout 150 ms** from the last valid, fully decoded `MOTOR_COMMAND`; **link watchdog 250 ms** from any valid, fully decoded frame of a known type. Heartbeats refresh only the link watchdog, so a live heartbeat with dead motor commands still causes a motor-command timeout latch.
- On timeout, E-stop, or driver fault: all PWM 0, DIR low, optional EN inactive, `enabled_mask=0`, integrated speed terms reset. Watchdog/E-stop/driver-fault latches require `RESET_FAULT` and return to BOOT_SAFE; a fresh zero command is then required before non-zero motion.
- Boot state is BOOT_SAFE with outputs disabled. It cannot leave BOOT_SAFE unless all six motor channels are configured and a valid zero command arrives. Default firmware uses `UnassignedMotorDriver`, so it cannot energise unknown pins.
- Invalid CRC / wrong length / out-of-range duty / bits outside six motors / excessive target RPM do not refresh the command timer and increment `consecutive_errors`.
- Encoder ISRs only update volatile counters; snapshots are taken with interrupts briefly disabled.

### Layer 4 — ESP32
- Relays are written inactive **before** `pinMode(OUTPUT)`; pumps are never on at boot. Servos start at `SERVO_SAFE_DEG`.
- BOOT_SAFE ignores servo/pump motion commands until `RESET_FAULT`.
- Link watchdog 500 ms from valid decoded frames: all pumps OFF, servos move to safe angles (config `SERVO_SAFE_ON_LINK_LOSS`), `WATCHDOG_LATCHED`.
- E-stop: pumps OFF first, servos safe, latch. Only `RESET_FAULT` clears; reset forces pumps OFF and servos safe and never restores prior pump state.

## 2. Failure matrix

| Failure | Motors | Pumps | Servos | Recovery required |
|---|---|---|---|---|
| Wireless link / base teleop exits | Pi latches after 0.6 s; bridge sends EMERGENCY_STOP → Teensy outputs off within ~100–200 ms; Teensy also times out at 250 ms at worst | ESP32 watchdog 500 ms and/or EMERGENCY_STOP → OFF | Safe angles on E-stop/watchdog | Fresh base heartbeat + confirmed `/rover/reset_emergency_stop` |
| Base teleop pauses >0.25 s between `/cmd_vel` | Motor controller zero immediately | Unaffected while base heartbeat continues | Unaffected | Release/press movement keys |
| `/cmd_vel` zero or key release | Zero wheel command on next 50 Hz tick (immediate; no coast ramp) | Unaffected | Unaffected | Normal operation |
| Pi↔Teensy serial unplug | Teensy command timeout 150 ms → PWM off, latch; Pi detects stale telemetry and latches | Unaffected unless E-stop propagation needed; Pi latch causes ESP32 E-stop via bridge if ESP32 serial is alive | – | Reconnect USB + confirmed reset |
| Pi↔ESP32 serial unplug | Motors continue only if wireless/base healthy; normally Pi latches on stale ESP32 (1 s) and stops motors | ESP32 watchdog 500 ms → OFF | Safe on watchdog | Reconnect USB + confirmed reset |
| Pi crash/reboot | Teensy watchdog stops motors within 250 ms | ESP32 watchdog stops pumps within 500 ms | Safe on watchdog | Pi restart: bridges auto-send RESET_FAULT on connect only if Pi safety state is unlatched; base heartbeat, zero command, and safety gates still required |
| Motor driver fault input active | Teensy DRIVER_FAULT, PWM off, latch | – | – | Remove fault, reset |
| Teensy firmware crash | Teensy outputs depend on hardware (PWM stops); Pi sees stale telemetry and latches; physical E-stop/power cut is the independent guarantee | – | – | Reset/restart |
| Software E-stop (request/service) | Pi latch → EMERGENCY_STOP to Teensy | OFF immediately | Safe angles | Confirmed reset |
| Physical E-stop pressed | Hard-wired driver enable/power removed immediately (independent of software); optional Teensy input latches | Use separate pump master switch/contactor to also remove pump power | Unpowered or safe | Release physical E-stop + confirmed reset |
| Encoders missing/invalid | Open-loop drive still possible; `/wheel/odometry` not published | – | – | Not a fault |
| Battery low | Not implemented; must be added with real battery monitor and safety policy | – | – | – |

## 3. Emergency-stop recovery procedure

E-stop is **latched**. No remote message can clear it; releasing the base key, reconnect, or restarting teleop is not enough.

1. Identify why it latched: read `/rover/emergency_stop` (`source`, `reason`) or the teleop/dashboard E-stop line.
2. Remove the cause: release physical E-stop, clear obstruction, reconnect serial/wireless, restore driver power/fault, keep hands clear of wheels/pumps/servos.
3. Ensure base teleop is running and healthy (`/base/heartbeat` fresh) and rover links are fresh; visible on teleop UI (`teensy=OK`, `esp32=OK`).
4. Have the operator explicitly confirm the area is safe and call:

```bash
ros2 service call /rover/reset_emergency_stop vishwa_interfaces/srv/ResetEmergencyStop \
  "{confirm: true, requested_by: operator_name}"
```

5. Expected: `success: true`; `/rover/emergency_stop.latched=false`; bridges send `RESET_FAULT`; Teensy returns to BOOT_SAFE then ACTIVE only after the bridge's zero command; ESP32 enters ACTIVE with all pumps OFF and servos safe. Rover `/rover/status.state` becomes `READY`.
6. If reset is refused, the response message names the stale item(s). If the firmware condition persists (e.g. physical E-stop still active), the Pi re-latches after the 1 s grace and reports source `teensy` or `esp32`.
7. Recovery never restores motion, pump or servo commands. Movement requires fresh keys; pumps require fresh toggle presses; servo presets require fresh key presses.

Science-only recovery (all pumps OFF, servos safe) uses `R` `R` in teleop or `ros2 service call /science/reset_safe_state vishwa_interfaces/srv/ResetScience "{confirm: true, requested_by: operator}"`. It is refused while rover E-stop is latched or ESP32 feedback is stale.

## 4. Integrating a physical emergency-stop switch

Recommended circuit (adapt to the real motor driver; no driver model is assumed):

1. Use a **normally-closed (NC)** mushroom-head E-stop with positive-opening contacts, rated for the control circuit.
2. Wire one NC contact in series with the **motor driver enable / STO / brake input** (or the coil of a safety contactor that switches motor power), so pressing it directly removes drive. If the driver has no enable input, use a contactor or a normally-open relay driven through the NC loop, never a switch that only signals the Teensy.
3. Optionally wire a second NC contact to `PIN_ESTOP_INPUT` (configure `ESTOP_INPUT_ENABLED=1`, active-low with pull-up) purely for software status/latching. Pulling it low makes the Teensy latch `ESTOP_LATCHED` and prevents software reset while it remains open.
4. Use a separate pump master switch/contactor in the pump supply if pumps must be hard-isolated; a software `ALL_PUMPS_OFF` cannot protect against a welded relay or firmware hang.
5. Wire the physical E-stop loop so that a disconnected wire also stops the rover (fail-safe NC). Do not rely on the Raspberry Pi, Teensy, ESP32, or the wireless link for the physical stop path.
6. Verify: press E-stop with Pi powered off and confirm motor drive/pump power is removed; release; confirm the Pi still shows `ESTOP_LATCHED` (if Teensy input used) and requires the confirmed reset service.

## 5. Startup safety state

- Teensy: BOOT_SAFE, outputs disabled, requires configured hardware + zero command to arm.
- ESP32: BOOT_SAFE, relays inactive before output enable, servos at safe angles; requires RESET_FAULT then ACTIVE; pumps stay OFF until explicit ON.
- Pi: `safety_manager` starts unlatched but `motion_allowed=false` until links, motor controller and base heartbeat are fresh; `motor_controller` and bridges output zero while safety state is missing.
- Base: teleop starts with no pump/servo/motion commands; pump toggles locked for 1.5 s; unknown E-stop treated as active. E-stop is requested on exit.
- Launch configuration gate: `config_status != VERIFIED` aborts both launches unless `allow_unverified_config:=true` (bench/software only).

## 6. Limitations and operational rules

- The software cannot detect a wheel runaway caused by a shorted motor driver; the physical E-stop/power disconnect and correct fusing are required.
- No battery low-voltage cut-off is implemented because no battery monitor/chemistry was specified. Do not rely on this software for over-discharge protection; add a BMS/fuse and, if monitored, a low-voltage safety action after hardware selection.
- After E-stop latch during motion, wheels stop immediately without a deceleration ramp. This is deliberate; ensure cargo/science payloads are secured.
- Keep people clear of the rover during first tests and whenever `allow_unverified_config:=true` or simulated/hardware links are being brought up.
- Never run two teleop nodes or two base workspaces in the same DDS domain; two heartbeats/commands would conflict.
- E-stop reset requires physical/operator confirmation; do not automate it without an equivalent independent safety assessment.
