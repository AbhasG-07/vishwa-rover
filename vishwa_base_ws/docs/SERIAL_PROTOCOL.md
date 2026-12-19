# VISHWA Serial Protocol (Raspberry Pi ↔ Teensy 4.1 / ESP32)

Both serial links use the same framing and CRC. The wire format is implemented independently in three places with identical tests:

- Python: `vishwa_common/protocol.py` (framing), `vishwa_teensy_bridge/codec.py`, `vishwa_esp32_bridge/codec.py`
- C++: `firmware/teensy_drive/serial_protocol.{h,cpp}`, `firmware/esp32_science/serial_protocol.{h,cpp}`

Default serial settings: **115200 baud, 8N1**, USB CDC serial. Baud is configurable in bridge YAML and firmware `config.h`; both ends must match (USB CDC ignores the rate physically but the field is kept consistent). The Pi opens the port non-blocking (`timeout=0`, short write timeout) and reconnects automatically. Firmware never uses blocking `delay()` in `loop()`.

## 1. Frame format

All multi-byte integers are **little-endian**.

```
Offset  Size  Field
0       1     SOF1 = 0xAA
1       1     SOF2 = 0x55
2       1     VERSION = 0x01
3       1     MSG_TYPE
4       2     SEQUENCE (uint16, wraps 65535 -> 0)
6       2     PAYLOAD_LENGTH (uint16, 0..64)
8       N     PAYLOAD (N = PAYLOAD_LENGTH)
8+N     2     CRC16 (uint16)
```

- Overhead: 10 bytes. Maximum frame: 74 bytes.
- **CRC:** CRC-16/CCITT-FALSE: polynomial `0x1021`, init `0xFFFF`, no input/output reflection, xorout `0x0000`. Computed over bytes `VERSION .. last payload byte` (i.e. offsets 2 through `7+N`). Known vector: `"123456789"` → `0x29B1`. CRC stored little-endian.
- Invalid frames (bad version, payload length >64, bad CRC, unknown message type, wrong payload length/range) are rejected and counted; they do **not** refresh watchdogs.
- Parser resynchronises byte-by-byte: when a candidate frame fails, only the first `0xAA` byte is dropped and the buffer is searched again, so a valid marker hidden inside a corrupt frame is recovered. The parser handles arbitrary chunking and markers split across reads.

### Python API

```python
from vishwa_common.protocol import FrameParser, encode_frame, crc16_ccitt_false
parser = FrameParser()
frames = parser.feed(chunk_bytes)          # returns list[Frame(version,msg_type,sequence,payload)]
raw = encode_frame(msg_type, sequence, payload)
```

Counters: `frames_ok`, `crc_errors`, `version_errors`, `length_errors`, `framing_errors`, `bytes_discarded`.

### C++ API

```cpp
vishwa::FrameParser parser;
vishwa::Frame frame;
if (parser.feedByte(byte, frame)) { /* frame.type, frame.sequence, frame.length, frame.payload */ }
size_t n = vishwa::encodeFrame(type, sequence, payload, len, out, capacity);
```

## 2. Message type registry

### Teensy drive link (`teensy:avr:teensy41`)

| Value | Name | Direction | Payload size |
|---|---|---|---|
| 1 | `MOTOR_COMMAND` | Pi → Teensy | 25 |
| 2 | `MOTOR_FEEDBACK` | Teensy → Pi | 54 |
| 3 | `MOTOR_STATUS` | Teensy → Pi | 20 |
| 4 | `EMERGENCY_STOP` | Pi → Teensy | 1 |
| 5 | `RESET_FAULT` | Pi → Teensy | 2 |
| 6 | `HEARTBEAT` | both | 8 |
| 7 | `CONFIGURATION` | Pi → Teensy | 3 |

#### 1 `MOTOR_COMMAND` (25 bytes)

| Offset | Type | Field |
|---|---|---|
| 0 | uint8 | `enable_mask` (bits 0..5; bit i enables motor i; 0 = all outputs disabled) |
| 1..12 | int16[6] | `target_rpm[i]` (wheel/motor RPM, + = forward; firmware rejects abs > `MOTOR_TARGET_RPM_LIMIT`) |
| 13..24 | int16[6] | `duty_permille[i]` (−1000..1000 feed-forward; firmware further limits to `MOTOR_MAX_DUTY_PERMILLE`) |

#### 2 `MOTOR_FEEDBACK` (54 bytes)

| Offset | Type | Field |
|---|---|---|
| 0..3 | uint32 | `timestamp_ms` (millis since Teensy boot) |
| 4..15 | int16[6] | `measured_rpm[i]` (logical wheel direction: + = forward; 0 with valid bit clear if encoder not configured) |
| 16..39 | int32[6] | `encoder_counts[i]` (raw signed x4 quadrature count; wraps modulo 2³²) |
| 40..51 | int16[6] | `applied_duty_permille[i]` (logical applied duty after limits, before electrical inversion) |
| 52 | uint8 | `encoder_valid_mask` (bit i only if encoder i physically configured) |
| 53 | uint8 | `enabled_mask` (mirrors commanded enable bits while ACTIVE; 0 otherwise) |

#### 3 `MOTOR_STATUS` (20 bytes)

| Offset | Type | Field |
|---|---|---|
| 0..3 | uint32 | `uptime_ms` |
| 4 | uint8 | `state`: 0 BOOT_SAFE, 1 ACTIVE, 2 WATCHDOG_LATCHED, 3 ESTOP_LATCHED, 4 DRIVER_FAULT |
| 5 | uint8 | `enabled_mask` |
| 6 | uint8 | `fault_mask`: bit0 DRIVER_UNCONFIGURED, bit1 DRIVER_FAULT, bit2 WATCHDOG, bit3 ESTOP, bit4 SERIAL (unused by firmware), bit5 INVALID_COMMAND |
| 7 | uint8 | `configured_mask` (bit i = driver pins configured for motor i) |
| 8..9 | uint16 | `command_age_ms` (age of last valid `MOTOR_COMMAND`, saturated) |
| 10..11 | uint16 | `watchdog_timeout_ms` (current link watchdog timeout, default 250) |
| 12..13 | uint16 | `command_timeout_ms` (150) |
| 14..15 | uint16 | `consecutive_errors` (invalid frames/payloads since last valid frame) |
| 16..17 | uint16 | `last_good_seq` (sequence of last valid `MOTOR_COMMAND`) |
| 18..19 | uint16 | `watchdog_remaining_ms` |

#### 4 `EMERGENCY_STOP` (1 byte)
`uint8 engage`: `1` latches E-stop immediately and disables outputs; `0` is a **no-op** (release requires `RESET_FAULT`). The Pi bridge re-sends `engage=1` at 10 Hz while latched.

#### 5 `RESET_FAULT` (2 bytes)
`uint8 clear_estop; uint8 clear_faults` (each 0/1; other values rejected).
- `clear_estop` clears the E-stop latch only if the optional hardware E-stop input is not active (or E-stop input is disabled).
- `clear_faults` clears WATCHDOG and DRIVER_FAULT latches only if no driver fault input is currently asserted.
- The controller always returns to **BOOT_SAFE** (never directly to ACTIVE). A new valid all-zero command with `enable_mask=0` is required to arm.

#### 6 `HEARTBEAT` (8 bytes)
`uint32 uptime_ms; uint8 state; uint8 reserved[3]` (reserved zero). Any valid heartbeat refreshes the link watchdog and proves the Pi bridge is alive.

#### 7 `CONFIGURATION` (3 bytes)
`uint8 opcode; uint16 value`.
- `opcode=1 GET_INFO`: firmware sends a `MOTOR_STATUS` immediately.
- `opcode=2 SET_WATCHDOG_MS`: `value` must be 50..2000; updates the runtime link watchdog and sends status. Pin mappings are compile-time in `config.h` and are intentionally **not** remotely writable.
- Other opcodes/values are rejected as invalid.

### ESP32 science link (`esp32:esp32:esp32`)

| Value | Name | Direction | Payload size |
|---|---|---|---|
| 1 | `SERVO_COMMAND` | Pi → ESP32 | 4 |
| 2 | `SERVO_STATUS` | ESP32 → Pi | 33 |
| 3 | `PUMP_COMMAND` | Pi → ESP32 | 2 |
| 4 | `PUMP_STATUS` | ESP32 → Pi | 11 |
| 5 | `EMERGENCY_STOP` | Pi → ESP32 | 1 |
| 6 | `RESET_FAULT` | Pi → ESP32 | 2 |
| 7 | `HEARTBEAT` | both | 8 |

#### 1 `SERVO_COMMAND` (4 bytes)

| Offset | Type | Field |
|---|---|---|
| 0 | uint8 | `servo_id`: 0 = all, 1..3 = channel |
| 1 | uint8 | `command`: 0 direct angle, 1/2/3 preset 1/2/3, 4 HOLD, 5 DETACH, 6 SAFE |
| 2..3 | int16 | `angle_cdeg` (hundredths of a degree; direct command requires 0..18000) |

Firmware validates the angle against that servo's configured `SERVO_MIN_DEG..SERVO_MAX_DEG` and rejects out-of-limit commands. HOLD keeps pulses at the current position (requires attached/configured servo); DETACH stops pulses (servo loses holding torque); SAFE moves to `SERVO_SAFE_DEG`.

#### 2 `SERVO_STATUS` (33 bytes)

| Offset | Type | Field |
|---|---|---|
| 0..3 | uint32 | `timestamp_ms` |
| 4..15 | float32[3] | `position_deg` (trajectory generator position — there is no servo position sensor) |
| 16..27 | float32[3] | `target_deg` |
| 28..30 | uint8[3] | `state`: 0 UNKNOWN, 1 AT_TARGET, 2 MOVING, 3 DETACHED, 4 UNCONFIGURED |
| 31 | uint8 | `attached_mask` (LEDC pulses currently attached) |
| 32 | uint8 | `fault_mask` (bit i = servo i unconfigured/invalid limits) |

Floats are IEEE-754 single precision, little-endian bit pattern.

#### 3 `PUMP_COMMAND` (2 bytes)
`uint8 pump_id; uint8 action`.
- `action=0 OFF`, `1 ON`: require `pump_id` 1..5 (0 rejected).
- `action=2 ALL_OFF`: `pump_id` ignored (0..5 accepted); switches every configured relay inactive.

#### 4 `PUMP_STATUS` (11 bytes)

| Offset | Type | Field |
|---|---|---|
| 0..3 | uint32 | `timestamp_ms` |
| 4 | uint8 | `on_mask` (logical pump state derived from read-back relay outputs, bits 0..4) |
| 5 | uint8 | `relay_mask` (read-back relay output levels translated by polarity) |
| 6 | uint8 | `fault_mask` (bit i = pump channel unconfigured) |
| 7 | uint8 | `configured_mask` |
| 8 | uint8 | `esp32_state`: 0 BOOT_SAFE, 1 ACTIVE, 2 ESTOP_LATCHED, 3 WATCHDOG_LATCHED |
| 9 | uint8 | `estop_latched` |
| 10 | uint8 | `watchdog_latched` |

There is no pump current/flow sensor; `on_mask` is the actual relay output state read back from the MCU pad, not a separate fluid-flow measurement.

#### 5 `EMERGENCY_STOP` (1 byte)
`engage=1`: latch E-stop, all pumps OFF immediately, servos commanded to safe angles. `0` is a no-op.

#### 6 `RESET_FAULT` (2 bytes)
`clear_estop; clear_faults`: clear requested latches, force ALL PUMPS OFF and servos SAFE, then if no latch remains enter ACTIVE. Pumps are never re-energised by reset; new ON commands are required later.

#### 7 `HEARTBEAT` (8 bytes)
`uint32 uptime_ms; uint8 state; uint8 reserved[3]`. Any valid frame refreshes the 500 ms link watchdog.

## 3. Teensy state machine and timing

```
BOOT_SAFE --(valid zero MOTOR_COMMAND: mask=0, all target/duty=0, driver configured 0x3F)--> ACTIVE
ACTIVE --(no valid MOTOR_COMMAND for 150 ms)--> WATCHDOG_LATCHED (outputs off)
ACTIVE --(no valid frame for 250 ms)--> WATCHDOG_LATCHED (outputs off)
any --(EMERGENCY_STOP engage=1 or hardware E-stop)--> ESTOP_LATCHED (outputs off)
any --(active driver fault input)--> DRIVER_FAULT (outputs off)
*_LATCHED --(RESET_FAULT clears remaining conditions)--> BOOT_SAFE
```

- Control loop: 200 Hz (`CONTROL_PERIOD_US=5000`). Encoder snapshot + RPM update and feedback frame at 20 Hz; status at 10 Hz; heartbeat at 10 Hz.
- `MOTOR_COMMAND` and `HEARTBEAT` from the Pi arrive at 50 Hz and 10 Hz respectively when the bridge runs.
- In BOOT_SAFE/latched states all PWM is 0, DIR low, optional EN inactive. Feedback `enabled_mask=0`.
- If `MOTOR_FEEDBACK` is not received, encoders are not configured (`ENCODER_COUNTS_PER_WHEEL_REV[i]` 0 or pins −1): `encoder_valid_mask` bits stay 0 and RPM is 0 — no synthetic encoder values.
- Default `VISHWA_MOTOR_DRIVER_TYPE=VISHWA_DRIVER_UNASSIGNED`: `configured_mask=0`, controller can never leave BOOT_SAFE; `FAULT_DRIVER_UNCONFIGURED` is reported.

## 4. ESP32 state machine and timing

```
BOOT_SAFE --(valid RESET_FAULT clearing all latches)--> ACTIVE (pumps OFF, servos safe)
ACTIVE --(no valid frame for 500 ms)--> WATCHDOG_LATCHED (pumps OFF, servos safe, outputs latched)
any --(EMERGENCY_STOP engage=1)--> ESTOP_LATCHED (pumps OFF, servos safe)
*_LATCHED --(RESET_FAULT clears remaining latches)--> ACTIVE (pumps still OFF; new ON required)
```

- Servo trajectory update every 10 ms (100 Hz); servo + pump status 10 Hz; heartbeat 10 Hz.
- In BOOT_SAFE and latched states, servo/pump commands are ignored. Heartbeats and reset are still processed.
- Relays are written to their inactive level **before** `pinMode(OUTPUT)` in `setup()`; pumps cannot glitch on at boot. No pump is ever switched on by reset.

## 5. Host-side protocol tests

```bash
cd ~/vishwa_rover_ws
g++ -std=c++17 -Wall -Wextra -Werror -I firmware/teensy_drive \
  firmware/teensy_drive/test/test_protocol.cpp firmware/teensy_drive/serial_protocol.cpp -o /tmp/teensy_protocol_test
/tmp/teensy_protocol_test          # "teensy_drive host protocol tests: PASS"
g++ -std=c++17 -Wall -Wextra -Werror -I firmware/esp32_science \
  firmware/esp32_science/test/test_protocol.cpp firmware/esp32_science/serial_protocol.cpp -o /tmp/esp32_protocol_test
/tmp/esp32_protocol_test           # "esp32_science host protocol tests: PASS"
```

Python tests: `vishwa_common/test/test_protocol.py`, `vishwa_teensy_bridge/test/test_codec.py`, `vishwa_esp32_bridge/test/test_codec.py` (run via `colcon test`). Both sides check the CRC vector, payload sizes, invalid field rejection, resynchronisation and sequence/byte layout.

## 6. Debugging the serial link

```bash
# Listen to raw Teensy frames (make sure the bridge is stopped or use a second adapter)
sudo stty -F /dev/vishwa-teensy 115200 raw -echo
xxd /dev/vishwa-teensy | head
# Check counters via ROS diagnostics/bridge logs; capture frames for offline decode:
ros2 topic echo --once /motor/status vishwa_interfaces/msg/MotorStatus
ros2 topic echo --once /science/pump_status vishwa_interfaces/msg/SciencePumpStatus
```

If the Pi bridge is not running, the Teensy stops after at most 150–250 ms and the ESP32 after 500 ms. If multiple bridges/terminals open the same device, serial bytes are split unpredictably; use the udev symlinks and one owner per port.
