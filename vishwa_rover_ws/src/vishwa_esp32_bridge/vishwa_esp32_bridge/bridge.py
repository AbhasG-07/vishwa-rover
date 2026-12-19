"""ROS 2 <-> ESP32 science-module serial bridge for the VISHWA rover."""

from __future__ import annotations

import time
from typing import Optional

import rclpy
import serial
from rclpy.node import Node

from vishwa_common.protocol import Frame, FrameParser, encode_frame
from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import (
    EmergencyStop,
    SafetyState,
    SciencePumpCommand,
    SciencePumpStatus,
    ScienceServoCommand,
    ScienceServoStatus,
)

from . import codec


class Esp32BridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("esp32_bridge")
        self.port_name = str(self.declare_parameter("port", "/dev/vishwa-esp32").value)
        self.baudrate = int(self.declare_parameter("baudrate", 115200).value)
        self.reconnect_interval_s = float(self.declare_parameter("reconnect_interval_s", 1.0).value)
        self.heartbeat_rate_hz = float(self.declare_parameter("heartbeat_rate_hz", 10.0).value)
        self.safety_tick_rate_hz = float(self.declare_parameter("safety_tick_rate_hz", 10.0).value)
        self.read_rate_hz = float(self.declare_parameter("read_rate_hz", 100.0).value)
        self.status_timeout_s = float(self.declare_parameter("status_timeout_s", 0.8).value)
        self.max_read_bytes_per_tick = int(self.declare_parameter("max_read_bytes_per_tick", 512).value)
        self.enforce_safety = bool(self.declare_parameter("enforce_safety", True).value)
        for name, value in (
            ("heartbeat_rate_hz", self.heartbeat_rate_hz),
            ("safety_tick_rate_hz", self.safety_tick_rate_hz),
            ("read_rate_hz", self.read_rate_hz),
            ("reconnect_interval_s", self.reconnect_interval_s),
            ("status_timeout_s", self.status_timeout_s),
        ):
            if value <= 0.0:
                raise ValueError(f"{name} must be > 0")
        if self.baudrate <= 0:
            raise ValueError("baudrate must be > 0")

        self.servo_status_pub = self.create_publisher(
            ScienceServoStatus, "/science/servo_status", qos_profile("telemetry")
        )
        self.pump_status_pub = self.create_publisher(
            SciencePumpStatus, "/science/pump_status", qos_profile("telemetry")
        )
        self.create_subscription(
            ScienceServoCommand,
            "/science/servo_command_resolved",
            self._on_servo_command,
            qos_profile("command_burst"),
        )
        self.create_subscription(
            SciencePumpCommand,
            "/science/pump_command_resolved",
            self._on_pump_command,
            qos_profile("command_burst"),
        )
        self.create_subscription(
            SafetyState, "/rover/safety_state", self._on_safety_state, qos_profile("state_latched")
        )
        self.create_subscription(
            EmergencyStop, "/rover/emergency_stop", self._on_estop, qos_profile("state_latched")
        )

        self.safety_state: Optional[SafetyState] = None
        self.estop: Optional[EmergencyStop] = None
        self.serial_port: Optional[serial.Serial] = None
        self.parser = FrameParser()
        self.tx_sequence = 0
        self._next_connect_attempt = 0.0
        self._next_connect_log = 0.0
        self._last_reject_log = 0.0
        self._last_decode_error_log = 0.0
        self.last_rx_monotonic: Optional[float] = None
        self._stale_logged = False
        self._prev_estop_latched = False
        self._reset_sent_for_connection = False
        self._start_monotonic = time.monotonic()

        self._read_timer = self.create_timer(1.0 / self.read_rate_hz, self._on_read)
        self._heartbeat_timer = self.create_timer(1.0 / self.heartbeat_rate_hz, self._on_heartbeat)
        self._safety_timer = self.create_timer(1.0 / self.safety_tick_rate_hz, self._on_safety_tick)

        self.get_logger().info(
            f"ESP32 bridge started: port={self.port_name} baud={self.baudrate} "
            f"enforce_safety={self.enforce_safety}"
        )

    # ------------------------------------------------------------------ inputs
    def _on_safety_state(self, msg: SafetyState) -> None:
        self.safety_state = msg

    def _on_estop(self, msg: EmergencyStop) -> None:
        self.estop = msg

    def _science_commands_allowed(self) -> bool:
        if not self.enforce_safety:
            return True
        return (
            self.safety_state is not None
            and bool(self.safety_state.motion_allowed)
            and not bool(self.safety_state.estop_latched)
            and not (self.estop is not None and (self.estop.latched or self.estop.active))
        )

    def _reject(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_reject_log >= 2.0:
            self._last_reject_log = now
            self.get_logger().warning(message)

    def _on_servo_command(self, msg: ScienceServoCommand) -> None:
        if not self._science_commands_allowed():
            self._reject("Ignoring servo command: emergency stop active or rover not armed")
            return
        if self.serial_port is None:
            self._reject("Ignoring servo command: ESP32 serial port is not connected")
            return
        try:
            angle_cdeg = int(round(float(msg.angle_deg) * 100.0)) if msg.command == ScienceServoCommand.DIRECT_ANGLE else 0
            payload = codec.encode_servo_command(
                codec.ServoCommandData(servo_id=int(msg.servo_id), command=int(msg.command), angle_cdeg=angle_cdeg)
            )
        except (codec.PayloadError, ValueError, OverflowError) as exc:
            self._reject(f"Rejected invalid servo command: {exc}")
            return
        self._write_payload(codec.MSG_SERVO_COMMAND, payload)

    def _on_pump_command(self, msg: SciencePumpCommand) -> None:
        if not self._science_commands_allowed():
            self._reject("Ignoring pump command: emergency stop active or rover not armed")
            return
        if self.serial_port is None:
            self._reject("Ignoring pump command: ESP32 serial port is not connected")
            return
        try:
            payload = codec.encode_pump_command(
                codec.PumpCommandData(pump_id=int(msg.pump_id), action=int(msg.action))
            )
        except codec.PayloadError as exc:
            self._reject(f"Rejected invalid pump command: {exc}")
            return
        self._write_payload(codec.MSG_PUMP_COMMAND, payload)

    # ------------------------------------------------------------------ serial
    def _try_open(self, now: float) -> None:
        if self.serial_port is not None or now < self._next_connect_attempt:
            return
        self._next_connect_attempt = now + self.reconnect_interval_s
        try:
            self.serial_port = serial.Serial(
                port=self.port_name,
                baudrate=self.baudrate,
                timeout=0.0,
                write_timeout=0.02,
            )
            self.serial_port.reset_input_buffer()
            self.serial_port.reset_output_buffer()
        except (serial.SerialException, OSError, ValueError) as exc:
            self.serial_port = None
            if now >= self._next_connect_log:
                self._next_connect_log = now + max(5.0, self.reconnect_interval_s)
                self.get_logger().warning(
                    f"ESP32 serial port {self.port_name} unavailable: {exc}. "
                    "Pumps must remain OFF; retrying."
                )
            return
        self.parser = FrameParser()
        self.last_rx_monotonic = None
        self._stale_logged = False
        self._prev_estop_latched = False
        self._reset_sent_for_connection = False
        self.get_logger().info(f"Opened ESP32 serial port {self.port_name} at {self.baudrate} baud")

    def _close_serial(self, reason: str) -> None:
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except (serial.SerialException, OSError):
                pass
        self.serial_port = None
        self.last_rx_monotonic = None
        self._stale_logged = False
        self._prev_estop_latched = False
        self._reset_sent_for_connection = False
        self.get_logger().warning(
            f"ESP32 serial link closed: {reason}. ESP32 watchdog switches all pumps OFF."
        )

    def _write_payload(self, msg_type: int, payload: bytes) -> bool:
        if self.serial_port is None:
            return False
        try:
            frame = encode_frame(msg_type, self.tx_sequence, payload)
            self.tx_sequence = (self.tx_sequence + 1) & 0xFFFF
            self.serial_port.write(frame)
            return True
        except (serial.SerialException, OSError) as exc:
            self._close_serial(f"write failed: {exc}")
            return False

    # ------------------------------------------------------------------ timers
    def _on_read(self) -> None:
        now = time.monotonic()
        if self.serial_port is None:
            self._try_open(now)
            if self.serial_port is None:
                return
        try:
            waiting = self.serial_port.in_waiting
            if waiting > 0:
                data = self.serial_port.read(min(waiting, self.max_read_bytes_per_tick))
                for frame in self.parser.feed(data):
                    self._handle_frame(frame)
        except (serial.SerialException, OSError) as exc:
            self._close_serial(f"read failed: {exc}")
            return

        now = time.monotonic()
        stale = self.last_rx_monotonic is None or (now - self.last_rx_monotonic) > self.status_timeout_s
        if stale and not self._stale_logged:
            self._stale_logged = True
            self.get_logger().error(
                "No valid frame from ESP32 within status timeout. "
                "ESP32 watchdog independently de-energises all pumps."
            )
        elif not stale and self._stale_logged:
            self._stale_logged = False
            self.get_logger().info("ESP32 serial link recovered")

    def _on_heartbeat(self) -> None:
        if self.serial_port is None:
            return
        uptime = int((time.monotonic() - self._start_monotonic) * 1000.0) & 0xFFFFFFFF
        self._write_payload(codec.MSG_HEARTBEAT, codec.encode_heartbeat(uptime, codec.STATE_ACTIVE))

    def _send_safe_reset(self) -> None:
        # Order matters: clear latches, force all pumps OFF, then command servos
        # safe. No pump ON command is ever replayed automatically.
        if not self._write_payload(codec.MSG_RESET_FAULT, codec.encode_reset_fault(True, True)):
            return
        self._write_payload(codec.MSG_PUMP_COMMAND, codec.encode_pump_command(codec.PumpCommandData(0, codec.PUMP_ACTION_ALL_OFF)))
        self._write_payload(
            codec.MSG_SERVO_COMMAND,
            codec.encode_servo_command(codec.ServoCommandData(0, codec.SERVO_CMD_SAFE, 0)),
        )
        self._reset_sent_for_connection = True
        self._prev_estop_latched = False
        self.get_logger().warning("Sent RESET_FAULT + ALL_PUMPS_OFF + servo SAFE to ESP32")

    def _on_safety_tick(self) -> None:
        if self.serial_port is None or self.estop is None:
            return
        if self.estop.latched or self.estop.active:
            self._prev_estop_latched = True
            self._write_payload(codec.MSG_EMERGENCY_STOP, codec.encode_emergency_stop(True))
            return
        if self._prev_estop_latched or not self._reset_sent_for_connection:
            self._send_safe_reset()

    # ------------------------------------------------------------------ frames
    def _handle_frame(self, frame: Frame) -> None:
        try:
            if frame.msg_type == codec.MSG_SERVO_STATUS:
                self._mark_rx()
                self._handle_servo_status(codec.decode_servo_status(frame.payload))
            elif frame.msg_type == codec.MSG_PUMP_STATUS:
                self._mark_rx()
                self._handle_pump_status(codec.decode_pump_status(frame.payload))
            elif frame.msg_type == codec.MSG_HEARTBEAT:
                codec.decode_heartbeat(frame.payload)
                self._mark_rx()
            else:
                self._log_decode_error(f"Unexpected frame type {frame.msg_type} from ESP32")
        except codec.PayloadError as exc:
            self._log_decode_error(f"Rejected ESP32 frame type={frame.msg_type} seq={frame.sequence}: {exc}")

    def _mark_rx(self) -> None:
        self.last_rx_monotonic = time.monotonic()

    def _log_decode_error(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_decode_error_log >= 1.0:
            self._last_decode_error_log = now
            self.get_logger().error(message)

    def _handle_servo_status(self, data: codec.ServoStatusData) -> None:
        msg = ScienceServoStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.firmware_timestamp_ms = int(data.timestamp_ms)
        msg.position_deg = [float(v) for v in data.position_deg]
        msg.target_deg = [float(v) for v in data.target_deg]
        msg.state = [int(v) for v in data.state]
        msg.attached_mask = int(data.attached_mask) & 0x07
        msg.fault_mask = int(data.fault_mask) & 0x07
        self.servo_status_pub.publish(msg)

    def _handle_pump_status(self, data: codec.PumpStatusData) -> None:
        msg = SciencePumpStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.firmware_timestamp_ms = int(data.timestamp_ms)
        msg.on_mask = int(data.on_mask) & 0x1F
        msg.relay_mask = int(data.relay_mask) & 0x1F
        msg.fault_mask = int(data.fault_mask) & 0x1F
        msg.configured_mask = int(data.configured_mask) & 0x1F
        msg.esp32_state = int(data.state)
        msg.estop_latched = 1 if data.estop_latched else 0
        msg.watchdog_latched = 1 if data.watchdog_latched else 0
        self.pump_status_pub.publish(msg)

    # ------------------------------------------------------------------ cleanup
    def close(self) -> None:
        if self.serial_port is not None:
            try:
                frame = encode_frame(codec.MSG_EMERGENCY_STOP, self.tx_sequence, codec.encode_emergency_stop(True))
                self.serial_port.write(frame)
            except (serial.SerialException, OSError):
                pass
            try:
                self.serial_port.close()
            except (serial.SerialException, OSError):
                pass
            self.serial_port = None


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = Esp32BridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # pragma: no cover
        if node is not None:
            node.get_logger().fatal(f"esp32_bridge terminated: {exc}")
        else:
            raise
        return 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
