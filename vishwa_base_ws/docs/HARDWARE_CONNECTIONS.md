# Hardware Connections and Integration Checklist

**No physical rover hardware was available while this software was produced.** Nothing below invents a pinout, driver model, encoder specification, motor rating, servo pulse range, relay polarity, camera RTSP path or battery chemistry. Unknowns are explicit `PLACEHOLDER` values. Fill them from measurements/datasheets, validate, then mark configuration `VERIFIED`.

## 1. System wiring overview

```mermaid
flowchart TB
  subgraph BASE["Base station"]
    LAP[Ubuntu 22.04 laptop<br/>192.168.10.10] --- ETHB[USB/Ethernet adapter]
    ETHB --- RKL[Rocket 5AC Lite<br/>+ sector antenna<br/>192.168.10.2]
  end
  RKL ===|"AirMAX transparent L2 bridge"| RKR[Rocket 5AC<br/>+ omni antenna<br/>192.168.10.3]
  subgraph ROVER["Rover"]
    RKR --- SW[Ethernet switch / Pi eth0]
    SW --- PI[Raspberry Pi 4<br/>192.168.10.20]
    SW --- CAM1[IP camera front<br/>192.168.10.101]
    SW --- CAM2[IP camera rear<br/>192.168.10.102]
    PI -->|"USB serial /dev/vishwa-teensy"| TEENSY[Teensy 4.1]
    PI -->|"USB serial /dev/vishwa-esp32"| ESP32[ESP32 DevKit]
    TEENSY -->|"PWM + DIR + optional EN / FAULT"| DRV[6-channel / 6x single motor drivers]
    DRV --> M[6 DC motors]
    ENC[6 encoders] --> TEENSY
    ESTOP[NC physical E-stop<br/>in driver enable / contactor coil circuit] --- DRV
    ESP32 -->|"GPIO to relay inputs (optocoupler/relay board)"| REL[5-channel relay board]
    REL -->|"isolated contact side + fused pump supply"| PUMPS[5 pumps]
    ESP32 -->|"PWM 50 Hz, 3.3 V logic"| SERVOS[3 servos with separate 5-6 V BEC supply]
    BAT[Battery + fuse + main switch] --- DRV
    BAT --- PUMPS
    BAT --- BEC[BECs: Pi 5V, servo 5-6V, ESP32 5V/3.3V, Teensy USB or 5V]
  end
```

Grounding: Pi, Teensy and ESP32 USB grounds are tied through the Pi/hub; servo and pump power grounds join at the power distribution point, not through logic GPIOs. Use a common star ground for signal integrity. Keep motor power wiring away from encoder cables; use twisted pairs/shielded cable and ferrites as needed.

## 2. Raspberry Pi 4 (Ubuntu 22.04, ROS 2 Humble)

- OS: Ubuntu 22.04.5 LTS 64-bit, ROS 2 Humble. Dedicated Ethernet `eth0` (verify with `ip -brief link`; placeholder `network.rover.interface`).
- Static IP `192.168.10.20/24` on the VISHWA interface. No default gateway unless a router exists.
- Two USB serial devices (Teensy 4.1 native USB CDC, ESP32 USB-UART bridge). Create stable udev symlinks `/dev/vishwa-teensy` and `/dev/vishwa-esp32` (template `udev/99-vishwa.rules`; fill IDs from `udevadm info -a -n /dev/ttyACM0`).
- Power: use a stable 5 V BEC/regulator for the Pi (>=3 A peak); USB power from a laptop is not acceptable on the rover. Add a fused main switch and brown-out protection.
- Base station gamepad: Kzly Gamepad USB `0079:181c` (`Kzly Gamepad`) enumerates as `/dev/input/js0` with stable link `/dev/input/by-id/usb-Kzly_Gamepad-joystick`; 8 axes, 15 buttons. `joystick_node` reads it through the Linux joystick API; the console user needs read permission (seat ACL or `input` group). See `GAMEPAD_MAPPING.md`.
- Cameras: two IP cameras on the same Ethernet switch; static IPs .101/.102; power from a separate regulated camera supply or PoE injectors as supported by the actual camera model.
- Optional battery/UPS HAT: only if it exposes Linux `power_supply` sysfs (`/sys/class/power_supply/<name>/voltage_now`, etc.). No battery chemistry or voltage thresholds are assumed; battery monitoring is disabled by default.

## 3. Teensy 4.1 drive controller

### 3.1 Hardware abstraction

- Pins/driver data are in `firmware/teensy_drive/config.h`.
- `MotorDriver` (abstract) → `UnassignedMotorDriver` (default; de-energised, `configured_mask=0`) or `PwmDirMotorDriver` (generic PWM+DIR+optional EN+fault input). To support another driver architecture (e.g. UART/VESC, SPI expander, CAN), add a `MotorDriver` subclass in `motor_driver.cpp`, implement `begin/setOutput/disableAll/updateFaults/configuredMask/faultMask`, and select it with `VISHWA_MOTOR_DRIVER_TYPE`.
- Positive logical duty/RPM must drive the wheel forward. Correct wiring reversals in `MOTOR_INVERT_DIRECTION[6]`; correct encoder counting direction in `ENCODER_INVERT_DIRECTION[6]`. ROS `motor_polarity` is an additional software correction applied to both command and feedback and should normally stay `+1` when firmware polarity is calibrated.

### 3.2 Placeholder checklist — fill every row before selecting `VISHWA_DRIVER_PWM_DIR`

| Constant / config | Current placeholder | What you must supply |
|---|---|---|
| `VISHWA_MOTOR_DRIVER_TYPE` | `VISHWA_DRIVER_UNASSIGNED` | Choose `VISHWA_DRIVER_PWM_DIR` (or implement your driver) |
| Driver model / datasheet | none | Actual motor driver board, logic levels, PWM frequency range, DIR/EN truth table, fault output behaviour |
| `PIN_MOTOR_PWM[6]` | −1 | Six PWM-capable Teensy pins (some Teensy timers share frequency groups; check PWM frequency feasibility) |
| `PIN_MOTOR_DIR[6]` | −1 | Six direction pins |
| `PIN_MOTOR_EN[6]` | −1 | Optional enable pins or −1; `MOTOR_ENABLE_ACTIVE_HIGH` |
| `PIN_MOTOR_FAULT[6]` | −1 | Optional driver fault outputs or −1; `MOTOR_FAULT_ACTIVE_LOW` |
| `MOTOR_INVERT_DIRECTION[6]` | all false | Per-motor direction calibration |
| `MOTOR_PWM_FREQUENCY_HZ` | 20000 | Driver-supported frequency |
| `MOTOR_PWM_RESOLUTION_BITS` | 10 | 1..15 supported by Teensy `analogWriteResolution` |
| `MOTOR_MAX_DUTY_PERMILLE` | 850 | Safe cap from motor voltage/current tests |
| `MOTOR_TARGET_RPM_LIMIT` | 300 | Mechanical/motor safe RPM |
| `MOTOR_CLOSED_LOOP_ENABLED`, `MOTOR_SPEED_KP/KI` | false, 0 | Enable only with valid encoders and tuned gains; otherwise leave open-loop feed-forward |
| `ENCODER_COUNTS_PER_WHEEL_REV[6]` | 0 | Measured/datasheet counts per **wheel** revolution including x4 and gear ratio; 0 disables encoder |
| `PIN_ENCODER_A/B[6]` | −1 | Interrupt-capable pins; `ENCODER_USE_PULLUP` per encoder output type |
| `ENCODER_INVERT_DIRECTION[6]` | false | Per-encoder direction calibration |
| `ESTOP_INPUT_ENABLED`, `PIN_ESTOP_INPUT`, polarity | false, −1 | Optional Teensy E-stop sense input; physical E-stop in driver enable/power circuit is still mandatory |

Motor channel mapping: firmware channels 0..5; initial ROS mapping is `[FL, ML, RL, FR, MR, RR]` with `wheel_sides=[0,0,0,1,1,1]` in `motors.yaml`. Re-map `wheel_sides`/`motor_polarity` if the wiring differs.

### 3.3 Physical emergency stop (mandatory)

Software E-stop is not a substitute for a physical safety circuit. Implement a **normally-closed (NC) mushroom E-stop** in series with the motor driver enable pins and/or the main motor power contactor coil so pressing it physically removes motor drive even if the Teensy, Pi, firmware or wireless link fails. If the actual driver has no enable input, switch the driver logic supply or a contactor; do not switch only the high-current path with a low-rated switch. Document the chosen circuit and test it with the Pi powered off. A second NC contact can feed the optional Teensy `PIN_ESTOP_INPUT` for status reporting, but the primary stop must be hard-wired.

### 3.4 Teensy build/upload

Arduino IDE: install Teensyduino (Teensy 4.1 core), open `firmware/teensy_drive/teensy_drive.ino`, select Board "Teensy 4.1", USB Type "Serial", and the Teensy port, then Upload. Arduino CLI:

```bash
arduino-cli compile --fqbn teensy:avr:teensy41 --warnings all firmware/teensy_drive
arduino-cli upload  --fqbn teensy:avr:teensy41 -p /dev/ttyACM0 firmware/teensy_drive
```

Do not power motors during the first upload. Verify status reports `BOOT_SAFE` with `configured_mask=0` until pins are deliberately filled.

## 4. ESP32 science module

### 4.1 Placeholder checklist (`firmware/esp32_science/config.h`)

| Constant / config | Current placeholder | What you must supply |
|---|---|---|
| Target board | ESP32 Dev Module (`esp32:esp32:esp32`) | Actual ESP32 board; adjust FQBN and safe GPIO list |
| `SERVO_PINS[3]` | −1 | Three safe output-capable GPIOs (avoid boot-strapping/flash pins; note ESP32 LEDC has limited channels, 3 used here) |
| `SERVO_MIN_DEG[3]`, `SERVO_MAX_DEG[3]` | 10/170 | Measured mechanical limits per servo (must stay within 0..180) |
| `SERVO_SAFE_DEG[3]` | 90 | Safe rest angle per servo (within limits) |
| `SERVO_PRESETS_DEG[3][3]` | 45/90/135 | Three preset positions per servo (must lie within limits). Keep teleop documentation in sync; presets are stored in firmware. |
| `SERVO_PULSE_MIN_US`, `SERVO_PULSE_MAX_US` | 500, 2500 | Actual servo datasheet pulse range (common 500–2500 µs is **not** assumed correct for your servo) |
| `SERVO_MAX_SPEED_DEG_PER_S[3]` | 120 | Safe slew speed per mechanism |
| `SERVO_SAFE_ON_LINK_LOSS` | true | Move to safe angles on comm loss (true) or hold last position (false) |
| `PUMP_RELAY_PINS[5]` | −1 | Five relay input GPIOs or −1 for unused channels |
| `PUMP_RELAY_ACTIVE_HIGH[5]` | true | Actual relay module input polarity |

The science controller also has `servo_min_deg`/`servo_max_deg` in `science_controller.yaml`; keep them equal to or stricter than firmware limits.

### 4.2 Electrical isolation and pump power

- Use a relay board with optocoupler/transistor inputs and flyback diodes or, preferably, relays whose coils are driven through a separate driver stage. ESP32 GPIO must never source/sink relay coil current directly.
- The relay **contact side** switches the pump power circuit. Power pumps from a separate, fused supply sized for pump inrush/stall current, with a flyback diode across each DC pump or an RC snubber for AC pumps. Do not power pumps from the ESP32 3V3/5V pin or USB.
- Keep contact-side wiring physically separated from logic ground; if the relay board is opto-isolated, do not accidentally common the grounds through the mounting or signal wiring unless the board requires it (check its datasheet). Add a flyback diode across each pump and a fuse per channel or per bank.
- Pumps are OFF at boot and after any communication loss/reset. Never wire a pump so that an inactive GPIO/floating input energises it: the chosen relay board must fail OFF when its input is unpowered/high-impedance. Verify with a multimeter before connecting pumps.
- A manual hardware override/kill switch (fused pump master switch or E-stop contactor) is recommended in addition to software ALL_PUMPS_OFF, so pumps can be isolated during servicing or a relay-weld fault.
- Servos draw inrush current; power them from a separate 5–6 V BEC rated for the total stall current, with the BEC ground tied to ESP32 ground. Add a large bulk capacitor near the servos. Do not power servos from the ESP32 regulator.
- If the servos are mechanically capable of colliding with the rover or pumps, choose `SERVO_SAFE_DEG` and presets that are collision-free with power removed and verify with low-current bench supply first.

### 4.3 ESP32 build/upload

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 --warnings all firmware/esp32_science
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/esp32_science
```

Requires ESP32 Arduino core 3.x (`ledcAttach(pin, freq, resolution)` API is used; validated with core 3.3.5). No external servo library is required.

## 5. Cameras

- Two independent IP cameras on Ethernet .101/.102. Configure H.264 main profile, 1280×720, 20 fps, ~2 Mbps, keyframe interval 2 s (GOP 40), audio disabled, CBR or capped VBR.
- RTSP path is vendor-specific and is a **placeholder** in both rover and base `config/cameras/{front,rear}.yaml`; set them identically on both sides. Credentials are read from `VISHWA_CAM_FRONT_USER/PASSWORD` and `VISHWA_CAM_REAR_USER/PASSWORD` environment variables and never stored in YAML.
- Camera status node only tests TCP reachability of port 554; it does not prove RTSP authentication or stream decode. Use `scripts/camera_benchmark.sh` from the base to verify stream parameters and decode rate.
- Camera models, ONVIF support, exact H.264/H.265 capabilities, RTP port ranges and power method are unknown. See `docs/camera_streaming.md`.

## 6. Network hardware

- Configure the Ubiquiti Rocket 5AC radios as a transparent Layer-2 bridge (bridge mode) with management IPs .2/.3. Confirm channel/width/airMAX settings in the radio UI; firmware and UI differ between Ubiquiti releases. Do not assume WMM/DSCP honouring until tested.
- Base computer dedicated Ethernet adapter name is a placeholder (`network.base.interface: eth0`); verify with `ip -brief link`. Set static IP 192.168.10.10/24.
- Provide a small Ethernet switch on the rover for Pi + two cameras + Rocket (unless the Rocket has a spare LAN port and cabling permits). Use shielded outdoor-rated Cat5e/6 for the radio runs and grounding per Ubiquiti guidance.

## 7. Configuration files and what they control

| File (rover `src/vishwa_rover_bringup/config/`) | Parameters |
|---|---|
| `metadata.yaml` | `config_status: UNVERIFIED_PLACEHOLDERS` / `VERIFIED` gate |
| `motors.yaml` | geometry, mapping, polarity, speed/accel limits, duty, odometry covariance, safety-required flags |
| `teensy_bridge.yaml` / `esp32_bridge.yaml` | serial port symlink, baud, rates, timeouts, safety enforcement |
| `science_controller.yaml` | servo min/max validation, status/safety freshness, safety enforcement |
| `safety.yaml` | heartbeat/telemetry/command timeouts, require base/ESP32 flags, reset grace |
| `robot_state.yaml` | aggregation/TF rates, topics frames, optional battery enable/path |
| `diagnostics.yaml` | interface, thresholds, serial ports |
| `camera_bridge.yaml` | camera status publish/probe timing |
| `cameras/front.yaml`, `rear.yaml` | RTSP host/port/path/transport, credential env names, target codec/resolution/fps/bitrate/GOP |
| `network.yaml` | ROS domain, RMW, discovery server, IPs, radio/camera addresses, reference ports |

Base equivalents: `teleop.yaml` (keymap, speeds, timing, grace), `dashboard.yaml`, `camera_viewer.yaml`, `diagnostics.yaml`, `cameras/*.yaml`, `network.yaml`, `metadata.yaml`.

Example configuration files are the checked-in files themselves; every placeholder is marked in comments. After editing, run:

```bash
source ~/vishwa_rover_ws/env.sh
ros2 run vishwa_rover_bringup validate_config            # should say OK after set VERIFIED
source ~/vishwa_base_ws/env.sh
ros2 run vishwa_base_bringup validate_config
```

## 8. Final hardware-integration sequence (do in this order)

1. Bench-verify logic supplies only (no motors, pumps, or servos connected); confirm boot-safe states with multimeter.
2. Fill Teensy driver/encoder pins and polarity; flash; verify `MOTOR_STATUS` configured mask 0x3F; test one motor at a time on blocks at low duty.
3. Verify encoder counts/RPM sign per wheel; only then enable odometry/closed-loop.
4. Fill ESP32 relay/servo pins/polarity/limits/presets/pulses; flash; verify pumps OFF at boot and servos move to safe.
5. Test each relay with a lamp/load before connecting a pump; test pump master switch/E-stop.
6. Verify physical E-stop in the driver enable/power circuit with Pi powered off.
7. Configure cameras, verify with `camera_benchmark.sh`, then set `VERIFIED` and run `rover_start.sh` / `base_start.sh`.
