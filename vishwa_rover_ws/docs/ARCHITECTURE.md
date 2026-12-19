# VISHWA Architecture

## 1. System context

```mermaid
flowchart LR
  subgraph BASE["Base station – Ubuntu 22.04 / ROS 2 Humble"]
    KB[Keyboard] --> TEL[vishwa_teleop<br/>deadman + TUI + pump/servo keys]
    TEL --> DASH[vishwa_dashboard]
    TEL --> CAMV[vishwa_camera_viewer]
    TEL --> DIAGB[vishwa_diagnostics<br/>ping/loss/ROS graph]
    CAMV -->|ffplay / GStreamer<br/>RTSP/RTP outside DDS| DISP[Two video windows]
  end
  subgraph RADIO["Ubiquiti AirMAX transparent L2 bridge"]
    BR[Base Rocket 5AC Lite + sector] --- RR[Rover Rocket 5AC + omni]
  end
  subgraph ROVER["Rover – Raspberry Pi 4 / ROS 2 Humble"]
    SAFE[vishwa_safety]
    MC[vishwa_motor_controller]
    TB[vishwa_teensy_bridge]
    EB[vishwa_esp32_bridge]
    SC[vishwa_science_controller]
    RS[vishwa_robot_state]
    DIAGR[vishwa_diagnostics]
    CAMB[vishwa_camera_bridge]
    SAFE --> MC
    MC --> TB
    TB --> MC
    SC --> EB
    EB --> SC
    MC --> RS
    TB --> RS
    EB --> RS
    SAFE --> RS
  end
  subgraph HW["Onboard hardware"]
    TEENSY[Teensy 4.1<br/>6 motors + encoders + watchdog]
    ESP32[ESP32<br/>3 servos + 5 relays/pumps]
    CAM1[IP camera front<br/>192.168.10.101]
    CAM2[IP camera rear<br/>192.168.10.102]
  end
  TEL -->|"/base/heartbeat 10 Hz, /cmd_vel, science/safety commands"| SAFE
  TEL -->|"/base/heartbeat, /cmd_vel"| MC
  TEL -->|"/science/servo_command, /science/pump_command"| SC
  TEL -->|"/safety/emergency_stop_request"| SAFE
  RS -->|"/rover/status 5 Hz"| TEL
  RS -->|"/rover/status"| DASH
  SAFE -->|"/rover/emergency_stop"| TEL
  DIAGR -->|"/diagnostics"| DASH
  DIAGR -->|"/diagnostics"| DIAGB
  TB <-->|"USB serial 115200<br/>framed CRC protocol"| TEENSY
  EB <-->|"USB serial 115200<br/>framed CRC protocol"| ESP32
  CAMB -.->|"TCP reachability probe only"| CAM1
  CAMB -.->|"TCP reachability probe only"| CAM2
  CAM1 -.->|"RTSP H.264 (independent stream)"| CAMV
  CAM2 -.->|"RTSP H.264 (independent stream)"| CAMV
```

## 2. Design decisions

1. **Two self-contained workspaces with byte-identical shared packages.** `vishwa_interfaces` and `vishwa_common` are canonical under `~/vishwa_rover_ws/src` and copied to the base by `scripts/sync_shared.sh`; `scripts/run_tests.sh` plus CI-style `diff -rq` verify they match.
2. **Fast DDS Discovery Server, unicast only.** A single server on the rover (`192.168.10.20:11811`) serves all CLIENT participants on both sides. This removes multicast discovery dependence over the transparent Layer-2 bridge, gives deterministic discovery ports, and works in both directions with no per-participant initial-peer port assumptions. Static initial peers were rejected because participant metatraffic port assignment (`13660 + 2*participant_id`) makes a single fixed peer port fragile as node processes restart. `ros2 topic list` / other introspection CLIs use CLIENT profiles here; use `ros2 topic echo <topic> <type>` for a node with a matching subscription, or a `SUPER_CLIENT` profile for full graph introspection (see NETWORK_CONFIGURATION.md).
3. **ROS 2 nodes are Python (`rclpy`); hard real-time and hardware-facing code is C++ firmware.** Six-motor PWM/encoder/watchdog loops run on the Teensy 4.1; servo slew and relay control run on the ESP32. The Pi handles validation, safety gating, kinematics and networking.
4. **Firmware pins and electrical details are compile-time configuration in `config.h`, behind HAL interfaces.** `MotorDriver` is abstract; `PwmDirMotorDriver` is one implementation and `UnassignedMotorDriver` is the safe default. Replacing a motor driver means adding a subclass and changing one config macro, not rewriting the controller.
5. **No fake feedback.** Encoders report valid only when physically configured (`ENCODER_COUNTS_PER_WHEEL_REV > 0`, both pins valid). Wheel odometry is published only when at least one valid encoder exists on each side; otherwise `/wheel/odometry` is not published and `robot_state` emits an identity `odom->base_link` TF only as a clearly logged placeholder for TF consumers. Battery `/battery/status` is published only when `battery_enabled: true` and a real sysfs power supply exists.
6. **Velocity commands are accepted only when safety allows them.** `motor_controller` requires fresh `/rover/safety_state` (`motion_allowed`) and a non-latched `/rover/emergency_stop`; `teensy_bridge` independently enforces the same before forwarding. This defence in depth means a bug in one node cannot move motors while the rover is latched.
7. **Zero velocity and timeout stop immediately.** `zero_command_is_immediate_stop: true`: a zero/stale `/cmd_vel`, deadman release, or safety stop produces zero wheel commands at the next 50 Hz tick. Acceleration/deceleration limits apply while ramping between non-zero speeds and when decelerating a non-zero target. This is intentionally stricter than a comfort-oriented deceleration ramp.
8. **Science commands go through a validator before the bridge.** Teleop publishes `/science/*_command`; `science_controller` validates channel, command, limits, safety gate, and pump configuration, then publishes `/science/*_command_resolved`; `esp32_bridge` encodes and sends. Pump toggles are resolved in teleop from the latest ESP32-reported `on_mask`, never from a local assumed toggle state.
9. **Video never traverses DDS.** Cameras are read directly by ffplay/GStreamer from the base over RTSP/RTP. DDS carries only low-rate `/camera/{front,rear}/status` (1 Hz) and TCP reachability probes from the rover.
10. **All configuration is external YAML + validated at launch.** Nodes declare matching defaults; launch files run a pure-Python validator before constructing any node. `UNVERIFIED_PLACEHOLDERS` in `metadata.yaml` blocks startup unless explicitly overridden.

## 3. Data flow sequences

### 3.1 Normal drive command

```mermaid
sequenceDiagram
  participant T as teleop_node (base)
  participant S as safety_manager (rover)
  participant M as motor_controller (rover)
  participant B as teensy_bridge (rover)
  participant F as Teensy firmware
  T->>S: /base/heartbeat (10 Hz, best effort)
  T->>M: /cmd_vel (20 Hz, reliable)
  T->>S: /cmd_vel (for freshness info)
  S->>M: /rover/safety_state (10 Hz, motion_allowed)
  S->>B: /rover/emergency_stop, /rover/safety_state
  M->>B: /wheel/commands (50 Hz, target RPM + duty + enable mask)
  B->>F: MOTOR_COMMAND frame (50 Hz)
  F-->>B: MOTOR_FEEDBACK (20 Hz) + MOTOR_STATUS (10 Hz) + HEARTBEAT (5 Hz)
  B->>M: /wheel/feedback, /motor/status
  M->>M: odometry integration
  M->>M: /wheel/odometry (20 Hz, only with valid encoders)
  F->>F: command timeout 150 ms / link watchdog 250 ms -> PWM off + latch
```

### 3.2 Wireless loss

```mermaid
sequenceDiagram
  participant T as teleop_node (base)
  participant S as safety_manager
  participant B as bridges
  participant H as Teensy / ESP32
  Note over T,S: Wireless link drops – no base message can arrive
  T--xB: /base/heartbeat stops
  S->>S: base heartbeat age > 0.6 s -> latch E-stop (base_link_loss)
  S->>S: publish /rover/emergency_stop (latched)
  B->>H: EMERGENCY_STOP frames (10 Hz) + zero wheel command (safety not allowed)
  H->>H: pumps OFF immediately; servos safe; motors PWM off + latch
  S-->>S: /rover/status state=ESTOP_LATCHED, motion_allowed=false
  Note over S,H: Recovery needs fresh base heartbeat + confirm=true reset service
```

### 3.3 Serial-loss independence

- Pi↔Teensy cable pulled: Teensy sees no valid `MOTOR_COMMAND` for 150 ms → `WATCHDOG_LATCHED`, PWM off; after 250 ms any valid frame would have refreshed link, so link watchdog also latches. Pi safety manager detects stale Teensy telemetry and latches Pi E-stop.
- Pi↔ESP32 cable pulled: ESP32 sees no valid frame for 500 ms → all pumps OFF, servos to safe angles, `WATCHDOG_LATCHED`. Pi safety manager detects stale ESP32 telemetry and latches E-stop.
- Pi reboot/Teensy crash: microcontrollers stop outputs independently; they never rely on a Pi message to stop.

## 4. Package responsibilities

### Rover
- **vishwa_motor_controller** – subscribes `/cmd_vel`, `/wheel/feedback`, `/rover/safety_state`, `/rover/emergency_stop`; publishes `/wheel/commands`, `/wheel/odometry`. Pure logic in `kinematics.py` (mapping, saturation, ramping, SE(2) integration).
- **vishwa_teensy_bridge** – owns `/dev/vishwa-teensy`; non-blocking serial read timer, 50 Hz command timer, 10 Hz heartbeat/safety timer, reconnect loop. Synthesises `STATE_OFFLINE` `/motor/status` and `CODE_SERIAL_LINK` `/motor/faults` on link failure; never fakes firmware data.
- **vishwa_esp32_bridge** – owns `/dev/vishwa-esp32`; forwards resolved servo/pump commands only if safety allows; on connect/reset sends `RESET_FAULT + PUMP ALL_OFF + SERVO SAFE`; never queues/replays commands across a disconnect.
- **vishwa_science_controller** – validation helper module + gates; `/science/reset_safe_state` service.
- **vishwa_safety** – pure `SafetyCore` state machine + ROS wrapper. Subscribes base heartbeat, `/cmd_vel`, `/wheel/commands` (motor-controller liveness), `/wheel/feedback`, `/motor/status`, `/science/pump_status`, `/science/servo_status`, E-stop requests. Publishes `/rover/emergency_stop`, `/rover/safety_state`, `/rover/heartbeat`. Owns `/rover/reset_emergency_stop`.
- **vishwa_robot_state** – aggregates `/rover/status` at 5 Hz; broadcasts TF `odom->base_link` at 20 Hz; optional sysfs battery monitor publishes `/battery/status`.
- **vishwa_camera_bridge** – `camera_status` node: per-camera background TCP probes; publishes `/camera/front/status` and `/camera/rear/status` at 1 Hz with `transient_local` durability.
- **vishwa_diagnostics** – `diagnostics_node`: publishes `/diagnostics` at 1 Hz with `vishwa_rover:system`, `:network_interface`, `:serial_devices`, `:safety`, `:motors`, `:science`.

### Base
- **vishwa_teleop** – single keyboard loop; backend abstraction `PygameBackend` (true key-up, SHIFT/CTRL modifiers) or `TerminalBackend` (portable TTY fallback using deadman pulses). `TeleopCore` is pure/tested.
- **vishwa_dashboard** – read-only event log or ANSI TUI (`-p tui:=true`) covering rover state, link flags, E-stop, battery, six motor speeds, servo positions, five pump states, and selected diagnostics.
- **vishwa_camera_viewer** – spawns/supervises one ffplay or GStreamer process per camera only after `/camera/<id>/status` reports ONLINE (configurable); restarts with delay; kills viewers when camera unreachable or node shuts down.
- **vishwa_diagnostics** – `diagnostics_node`: threaded ICMP monitors for rover Pi, rover radio, base radio, both cameras; rolling loss/RTT/jitter summaries; rover heartbeat/diagnostics freshness; camera status; expected ROS node graph. Publishes `/base/diagnostics`.

## 5. Topic architecture

All topic endpoints obtain QoS from `vishwa_common/config/qos_profiles.yaml`:

| Profile | Reliability | Durability | History/depth |
|---|---|---|---|
| `state_latched` | RELIABLE | TRANSIENT_LOCAL | KEEP_LAST 1 |
| `command_latest` | RELIABLE | VOLATILE | KEEP_LAST 1 |
| `command_burst` | RELIABLE | VOLATILE | KEEP_LAST 10 |
| `telemetry` | RELIABLE | VOLATILE | KEEP_LAST 5 |
| `diagnostics` | RELIABLE | VOLATILE | KEEP_LAST 10 |
| `heartbeat` | BEST_EFFORT | VOLATILE | KEEP_LAST 1 |
| `sensor_data` | BEST_EFFORT | VOLATILE | KEEP_LAST 5 (future sensors) |

### Drive
| Topic | Type | Publisher → Subscriber | Rate | QoS |
|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | base `teleop_node` → `motor_controller`, `safety_manager`, `robot_state` | 20 Hz while teleop runs (zero when idle) | `command_latest` |
| `/wheel/commands` | `vishwa_interfaces/WheelCommand` | `motor_controller` → `teensy_bridge`, `safety_manager` | 50 Hz | `command_latest` |
| `/wheel/feedback` | `vishwa_interfaces/WheelFeedback` | `teensy_bridge` → `motor_controller`, `safety_manager`, `robot_state` | 20 Hz from Teensy | `telemetry` |
| `/wheel/odometry` | `nav_msgs/Odometry` | `motor_controller` → `robot_state` | 20 Hz, only with fresh valid encoders | `telemetry` |
| `/motor/status` | `vishwa_interfaces/MotorStatus` | `teensy_bridge` → `safety_manager`, `robot_state`, `/diagnostics` consumer | 10 Hz (0.5 Hz offline synthetic) | `telemetry` |
| `/motor/faults` | `vishwa_interfaces/MotorFault` | `teensy_bridge` → `/diagnostics` consumers (events) | on change | `command_burst` |

### Science
| Topic / service | Type | Publisher → Subscriber | Rate | QoS |
|---|---|---|---|---|
| `/science/servo_command` | `vishwa_interfaces/ScienceServoCommand` | base teleop → `science_controller` | on key press | `command_burst` |
| `/science/servo_command_resolved` | `vishwa_interfaces/ScienceServoCommand` | `science_controller` → `esp32_bridge` | on accepted command | `command_burst` |
| `/science/servo_status` | `vishwa_interfaces/ScienceServoStatus` | `esp32_bridge` → `science_controller`, `safety_manager`, `robot_state`, `dashboard` | 10 Hz | `telemetry` |
| `/science/pump_command` | `vishwa_interfaces/SciencePumpCommand` | base teleop → `science_controller` | on key press | `command_burst` |
| `/science/pump_command_resolved` | `vishwa_interfaces/SciencePumpCommand` | `science_controller` → `esp32_bridge` | on accepted command | `command_burst` |
| `/science/pump_status` | `vishwa_interfaces/SciencePumpStatus` | `esp32_bridge` → `science_controller`, `safety_manager`, `robot_state`, base teleop, dashboard | 10 Hz | `telemetry` |
| `/science/reset_safe_state` | `vishwa_interfaces/ResetScience` service | base teleop / operator → `science_controller` | on request | reliable service |

### System / safety
| Topic / service | Type | Publisher → Subscriber | Rate | QoS |
|---|---|---|---|---|
| `/rover/status` | `vishwa_interfaces/RoverStatus` | `robot_state` → base teleop, dashboard, base diagnostics | 5 Hz | `telemetry` |
| `/rover/heartbeat` | `vishwa_interfaces/Heartbeat` | `safety_manager` → base diagnostics, dashboard | 2 Hz | `heartbeat` |
| `/base/heartbeat` | `vishwa_interfaces/Heartbeat` | base teleop → `safety_manager` | 10 Hz | `heartbeat` |
| `/rover/emergency_stop` | `vishwa_interfaces/EmergencyStop` | `safety_manager` → teleop, dashboard, both bridges, motor controller, science controller, robot state | on change + 2 Hz | `state_latched` |
| `/rover/safety_state` | `vishwa_interfaces/SafetyState` | `safety_manager` → motor controller, both bridges, science controller, robot state, diagnostics, teleop (via status) | 10 Hz | `state_latched` |
| `/safety/emergency_stop_request` | `vishwa_interfaces/EmergencyStopRequest` | base teleop → `safety_manager` | on exit/event | `command_burst` |
| `/rover/reset_emergency_stop` | `vishwa_interfaces/ResetEmergencyStop` service | operator → `safety_manager` | on request | reliable service |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | rover `diagnostics_node` → base diagnostics, dashboard | 1 Hz | `diagnostics` |
| `/base/diagnostics` | `diagnostic_msgs/DiagnosticArray` | base `diagnostics_node` → dashboard | 1 Hz | `diagnostics` |

### Cameras and reserved sensors
| Topic | Type | Publisher → Subscriber | Rate | QoS |
|---|---|---|---|---|
| `/camera/front/status` | `vishwa_interfaces/CameraStatus` | rover `camera_status` → base viewer, diagnostics, dashboard | 1 Hz | `state_latched` |
| `/camera/rear/status` | `vishwa_interfaces/CameraStatus` | rover `camera_status` → base viewer, diagnostics, dashboard | 1 Hz | `state_latched` |
| `/battery/status` | `vishwa_interfaces/BatteryStatus` | rover `robot_state` **only if `battery_enabled: true`** → robot_state cache, base dashboard via `/rover/status` | 1 Hz | `telemetry` |
| `/imu/data`, `/gps/fix` | `sensor_msgs/Imu`, `sensor_msgs/NavSatFix` | **Not implemented – no IMU/GPS hardware specified** | – | future `sensor_data` |

Topics are global within `ROS_DOMAIN_ID=25`; base nodes subscribe only to the low-rate topics listed above, so rover-internal high-rate topics do not traverse the wireless link. No image/video topic exists.

## 6. Odometry / TF and future SLAM/Nav2

- `wheel/odometry` integrates midpoint SE(2) from mean left/right wheel RPM, using `track_width_m * skid_steer_track_scale` as effective track width. Covariances are configurable diagonal estimates; z/roll/pitch are marked unobserved (1000).
- `robot_state` broadcasts TF `odom -> base_link`. A future `robot_state_publisher` URDF can add static geometry frames; add a `base_link -> laser/imu/gps` chain when sensors exist. Nav2 can consume `/wheel/odometry` + `/scan` when LiDAR is added; no fake scan or sensor publisher exists now.
- Future high-rate sensors should use `sensor_data` (best effort) and stay local unless explicitly required over the link. Video must remain outside DDS.

## 7. Interface inventory (`vishwa_interfaces`)

Messages: `WheelCommand`, `WheelFeedback`, `MotorStatus`, `MotorFault`, `EmergencyStop`, `EmergencyStopRequest`, `SafetyState`, `Heartbeat`, `ScienceServoCommand`, `ScienceServoStatus`, `SciencePumpCommand`, `SciencePumpStatus`, `RoverStatus`, `BatteryStatus`, `CameraStatus`.
Services: `ResetEmergencyStop`, `ResetScience`.
