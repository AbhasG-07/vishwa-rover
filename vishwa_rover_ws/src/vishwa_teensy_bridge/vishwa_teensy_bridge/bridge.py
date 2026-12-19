"""ROS 2 <-> Teensy 4.1 serial bridge for the VISHWA rover."""

from __future__ import annotations

import time
from typing import Dict, Optional, Tuple

import rclpy
import serial
from rclpy.node import Node

from vishwa_common.protocol import Frame, FrameParser, encode_frame
from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import (
    EmergencyStop,
    MotorFault,
    MotorStatus,
    SafetyState,
    WheelCommand,
    WheelFeedback,
)

from . import codec

_SYSTEM = MotorFault.MOTOR_SYSTEM


class TeensyBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("teensy_bridge")

        self.port_name = str(self.declare_parameter("port", "/dev/vishwa-teensy").value)
        self.baudrate = int(self.declare_parameter("baudrate", 115200).value)
        self.reconnect_interval_s = float(self.declare_parameter("reconnect_interval_s", 1.0).value)
        self.command_rate_hz = float(self.declare_parameter("command_rate_hz", 50.0).value)
        self.heartbeat_rate_hz = float(self.declare_parameter("heartbeat_rate_hz", 10.0).value)
        self.safety_tick_rate_hz = float(self.declare_parameter("safety_tick_rate_hz", 10.0).value)
        self.read_rate_hz = float(self.declare_parameter("read_rate_hz", 100.0).value)
        self.status_timeout_s = float(self.declare_parameter("status_timeout_s", 0.5).value)
        self.max_read_bytes_per_tick = int(self.declare_parameter("max_read_bytes_per_tick", 512).value)
        self.enforce_safety = bool(self.declare_parameter("enforce_safety", True).value)
        self._validate_rates()

        self.feedback_pub = self.create_publisher(
            WheelFeedback, "/wheel/feedback", qos_profile("telemetry")
        )
        self.status_pub = self.create_publisher(
            MotorStatus, "/motor/status", qos_profile("telemetry")
        )
        self.fault_pub = self.create_publisher(
            MotorFault, "/motor/faults", qos_profile("command_burst")
        )
        self.create_subscription(
            WheelCommand, "/wheel/commands", self._on_wheel_command, qos_profile("command_latest")
        )
        self.create_subscription(
            SafetyState, "/rover/safety_state", self._on_safety_state, qos_profile("state_latched")
        )
        self.create_subscription(
            EmergencyStop, "/rover/emergency_stop", self._on_estop, qos_profile("state_latched")
        )

        self.safety_state: Optional[SafetyState] = None
        self.estop: Optional[EmergencyStop] = None
        self.latest_command = WheelCommand()
        self.latest_command.header.frame_id = "wheel_command"

        self.serial_port: Optional[serial.Serial] = None
        self.parser = FrameParser()
        self.tx_sequence = 0
        self.baud_configured = False
        self._next_connect_attempt = 0.0

        self.last_rx_monotonic: Optional[float] = None
        self.last_status_monotonic: Optional[float] = None
        self.last_feedback_monotonic: Optional[float] = None
        self._link_fault_active = False
        self._prev_estop_latched = False
        self._reset_sent_for_connection = False
        self._next_offline_status = 0.0
        self._next_connect_log = 0.0
        self._last_decode_error_log = 0.0
        self._active_faults: Dict[Tuple[int, int], str] = {}
        self._last_feedback_seq: Optional[int] = None

        self._read_timer = self.create_timer(1.0 / self.read_rate_hz, self._on_read)
        self._command_timer = self.create_timer(1.0 / self.command_rate_hz, self._on_command)
        self._heartbeat_timer = self.create_timer(1.0 / self.heartbeat_rate_hz, self._on_heartbeat)
        self._safety_timer = self.create_timer(1.0 / self.safety_tick_rate_hz, self._on_safety_tick)

        self.get_logger().info(
            f"Teensy bridge started: port={self.port_name} baud={self.baudrate} "
            f"enforce_safety={self.enforce_safety}"
        )

    def _validate_rates(self) -> None:
        for name, value in (
            ("command_rate_hz", self.command_rate_hz),
            ("heartbeat_rate_hz", self.heartbeat_rate_hz),
            ("safety_tick_rate_hz", self.safety_tick_rate_hz),
            ("read_rate_hz", self.read_rate_hz),
            ("reconnect_interval_s", self.reconnect_interval_s),
            ("status_timeout_s", self.status_timeout_s),
        ):
            if value <= 0.0:
                raise ValueError(f"{name} must be > 0, got {value}")
        if self.baudrate <= 0:
            raise ValueError("baudrate must be > 0")
        if not 1 <= self.max_read_bytes_per_tick <= 8192:
            raise ValueError("max_read_bytes_per_tick out of range")

    # ------------------------------------------------------------------ inputs
    def _on_wheel_command(self, msg: WheelCommand) -> None:
        if len(msg.target_rpm) != 6 or len(msg.duty_permille) != 6:
            self.get_logger().error("Ignoring /wheel/commands with wrong array length")
            return
        self.latest_command = msg

    def _on_safety_state(self, msg: SafetyState) -> None:
        self.safety_state = msg

    def _on_estop(self, msg: EmergencyStop) -> None:
        self.estop = msg

    # ------------------------------------------------------------------ serial
    def _now(self) -> float:
        return time.monotonic()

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
        except (serial.SerialException, OSError, ValueError) as exc:
            self.serial_port = None
            if now >= self._next_connect_log:
                self._next_connect_log = now + max(5.0, self.reconnect_interval_s)
                self.get_logger().warning(
                    f"Teensy serial port {self.port_name} unavailable: {exc}. "
                    "Rover remains in safe state; retrying."
                )
            self._set_link_fault(True)
            return

        try:
            self.serial_port.reset_input_buffer()
            self.serial_port.reset_output_buffer()
        except (serial.SerialException, OSError):
            pass
        self.parser = FrameParser()
        self.last_rx_monotonic = None
        self.last_status_monotonic = None
        self.last_feedback_monotonic = None
        self._prev_estop_latched = False
        self._reset_sent_for_connection = False
        self._next_offline_status = 0.0
        self.get_logger().info(f"Opened Teensy serial port {self.port_name} at {self.baudrate} baud")
        # Request an immediate status snapshot; harmless if the Teensy is still booting.
        self._write_payload(codec.MSG_CONFIGURATION, codec.encode_configuration(codec.CONFIG_OPCODE_GET_INFO, 0))

    def _close_serial(self, reason: str) -> None:
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except (serial.SerialException, OSError):
                pass
        self.serial_port = None
        self.last_rx_monotonic = None
        self.last_status_monotonic = None
        self.last_feedback_monotonic = None
        self._prev_estop_latched = False
        self._reset_sent_for_connection = False
        self.get_logger().warning(f"Teensy serial link closed: {reason}")
        self._set_link_fault(True)
        self._publish_offline_status()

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

    def _link_fresh(self, now: float) -> bool:
        return (
            self.serial_port is not None
            and self.last_rx_monotonic is not None
            and (now - self.last_rx_monotonic) <= self.status_timeout_s
        )

    # ------------------------------------------------------------------ timers
    def _on_read(self) -> None:
        now = self._now()
        if self.serial_port is None:
            self._try_open(now)
            if self.serial_port is None:
                self._maybe_publish_offline(now)
                return

        try:
            waiting = self.serial_port.in_waiting
            if waiting > 0:
                data = self.serial_port.read(min(waiting, self.max_read_bytes_per_tick))
                for frame in self.parser.feed(data):
                    self._handle_frame(frame, now)
        except (serial.SerialException, OSError) as exc:
            self._close_serial(f"read failed: {exc}")
            return

        now = self._now()
        if self.last_rx_monotonic is not None and (now - self.last_rx_monotonic) > self.status_timeout_s:
            if not self._link_fault_active:
                self.get_logger().error(
                    f"No valid Teensy frame for more than {self.status_timeout_s:.2f}s; "
                    "publishing OFFLINE status. Teensy watchdog stops motors independently."
                )
            self._set_link_fault(True)
            self._maybe_publish_offline(now)
        elif self.serial_port is not None and self.last_rx_monotonic is None:
            # Connected but the microcontroller has not spoken yet.
            self._maybe_publish_offline(now)

    def _maybe_publish_offline(self, now: float) -> None:
        if now >= self._next_offline_status:
            self._next_offline_status = now + 0.5
            self._publish_offline_status()

    def _on_command(self) -> None:
        if self.serial_port is None:
            return
        command = self._command_to_send()
        try:
            payload = codec.encode_motor_command(command)
        except codec.PayloadError as exc:
            self.get_logger().error(f"Refusing to encode invalid motor command: {exc}")
            command = codec.MotorCommandData()
            payload = codec.encode_motor_command(command)
        self._write_payload(codec.MSG_MOTOR_COMMAND, payload)

    def _command_to_send(self) -> codec.MotorCommandData:
        allowed = True
        if self.enforce_safety:
            allowed = (
                self.safety_state is not None
                and bool(self.safety_state.motion_allowed)
                and not bool(self.safety_state.estop_latched)
                and not (self.estop is not None and (self.estop.latched or self.estop.active))
            )
        if not allowed:
            return codec.MotorCommandData()  # enable_mask=0, zero targets and duty.

        msg = self.latest_command
        target_rpm = [int(max(-32768, min(32767, round(float(v))))) for v in msg.target_rpm]
        duty = [int(max(-1000, min(1000, int(v)))) for v in msg.duty_permille]
        enable_mask = int(msg.enable_mask) & 0x3F
        if enable_mask == 0:
            return codec.MotorCommandData()
        return codec.MotorCommandData(enable_mask=enable_mask, target_rpm=target_rpm, duty_permille=duty)

    def _on_heartbeat(self) -> None:
        if self.serial_port is None:
            return
        uptime = int((self._now() - self._start_monotonic) * 1000.0) & 0xFFFFFFFF
        self._write_payload(codec.MSG_HEARTBEAT, codec.encode_heartbeat(uptime, codec.STATE_ACTIVE))

    def _on_safety_tick(self) -> None:
        if self.serial_port is None or self.estop is None:
            return
        if self.estop.latched or self.estop.active:
            # Re-send periodically so a transient serial corruption cannot skip the latch.
            self._prev_estop_latched = True
            self._write_payload(codec.MSG_EMERGENCY_STOP, codec.encode_emergency_stop(True))
            return
        if self._prev_estop_latched or not self._reset_sent_for_connection:
            # Transition latched->released (explicit operator reset) or first
            # connection with no latched stop: clear firmware latches, then wait
            # for zero commands. Never sent while the stop is still asserted.
            if self._write_payload(codec.MSG_RESET_FAULT, codec.encode_reset_fault(True, True)):
                self._reset_sent_for_connection = True
                self._prev_estop_latched = False
                self.get_logger().warning("Sent RESET_FAULT to Teensy; controller must re-arm with a zero command")

    _start_monotonic = time.monotonic()

    # ------------------------------------------------------------------ frames
    def _handle_frame(self, frame: Frame, now: float) -> None:
        try:
            if frame.msg_type == codec.MSG_MOTOR_FEEDBACK:
                self._handle_feedback(frame, now, codec.decode_motor_feedback(frame.payload))
            elif frame.msg_type == codec.MSG_MOTOR_STATUS:
                self._handle_status(frame, now, codec.decode_motor_status(frame.payload))
            elif frame.msg_type == codec.MSG_HEARTBEAT:
                codec.decode_heartbeat(frame.payload)
                self._mark_rx(now)
            else:
                self._log_decode_error(f"Unexpected frame type {frame.msg_type} from Teensy")
                return
        except codec.PayloadError as exc:
            self._log_decode_error(f"Rejected Teensy frame type={frame.msg_type} seq={frame.sequence}: {exc}")

    def _mark_rx(self, now: float) -> None:
        self.last_rx_monotonic = now
        if self._link_fault_active:
            self.get_logger().info("Teensy serial link recovered")
        self._set_link_fault(False)

    def _log_decode_error(self, message: str) -> None:
        now = self._now()
        if now - self._last_decode_error_log >= 1.0:
            self._last_decode_error_log = now
            self.get_logger().error(message)

    def _handle_feedback(self, frame: Frame, now: float, data: codec.MotorFeedbackData) -> None:
        self._mark_rx(now)
        self.last_feedback_monotonic = now
        self._last_feedback_seq = frame.sequence
        msg = WheelFeedback()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.sequence = int(frame.sequence)
        msg.firmware_timestamp_ms = int(data.timestamp_ms)
        msg.measured_rpm = [float(v) for v in data.measured_rpm]
        msg.encoder_counts = [int(v) for v in data.encoder_counts]
        msg.applied_duty_permille = [int(v) for v in data.applied_duty_permille]
        msg.encoder_valid_mask = int(data.encoder_valid_mask) & 0x3F
        msg.enabled_mask = int(data.enabled_mask) & 0x3F
        self.feedback_pub.publish(msg)

    def _handle_status(self, frame: Frame, now: float, data: codec.MotorStatusData) -> None:
        self._mark_rx(now)
        self.last_status_monotonic = now
        msg = MotorStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.state = int(data.state)
        msg.state_name = codec.STATE_NAMES.get(int(data.state), f"UNKNOWN_{data.state}")
        msg.uptime_ms = int(data.uptime_ms)
        msg.watchdog_remaining_ms = int(data.watchdog_remaining_ms)
        msg.watchdog_timeout_ms = int(data.watchdog_timeout_ms)
        msg.command_timeout_ms = int(data.command_timeout_ms)
        msg.command_age_ms = int(data.command_age_ms)
        msg.enabled_mask = int(data.enabled_mask) & 0x3F
        msg.fault_mask = int(data.fault_mask)
        msg.configured_mask = int(data.configured_mask) & 0x3F
        msg.consecutive_errors = int(data.consecutive_errors)
        msg.last_good_seq = int(data.last_good_seq)
        self.status_pub.publish(msg)
        self._sync_faults(self._faults_from_status(data), now)

    def _publish_offline_status(self) -> None:
        msg = MotorStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.state = MotorStatus.STATE_OFFLINE
        msg.state_name = "OFFLINE"
        msg.fault_mask = MotorStatus.FAULT_SERIAL
        self.status_pub.publish(msg)
        self._sync_faults(
            {(_SYSTEM, MotorFault.CODE_SERIAL_LINK): f"Teensy serial link unavailable ({self.port_name})"},
            self._now(),
        )

    def _set_link_fault(self, active: bool) -> None:
        if active == self._link_fault_active:
            return
        self._link_fault_active = active
        # Fault state is synchronised on the next status/offline publication.

    @staticmethod
    def _faults_from_status(data: codec.MotorStatusData) -> Dict[Tuple[int, int], str]:
        desired: Dict[Tuple[int, int], str] = {}
        for i in range(6):
            if not (data.configured_mask & (1 << i)):
                desired[(i, MotorFault.CODE_DRIVER_UNCONFIGURED)] = (
                    f"Motor {i} driver output is not fully configured in Teensy config.h"
                )
        if data.fault_mask & codec.FAULT_DRIVER_FAULT:
            desired[(_SYSTEM, MotorFault.CODE_DRIVER_FAULT)] = "Teensy reports an active motor-driver fault"
        if data.fault_mask & codec.FAULT_WATCHDOG:
            desired[(_SYSTEM, MotorFault.CODE_WATCHDOG)] = "Teensy watchdog is latched (link or motor-command timeout)"
        if data.fault_mask & codec.FAULT_ESTOP:
            desired[(_SYSTEM, MotorFault.CODE_ESTOP)] = "Teensy emergency stop is latched"
        if data.fault_mask & codec.FAULT_INVALID_COMMAND:
            desired[(_SYSTEM, MotorFault.CODE_INVALID_COMMAND)] = "Teensy rejected one or more invalid frames"
        if data.state > codec.STATE_DRIVER_FAULT:
            desired[(_SYSTEM, MotorFault.CODE_UNKNOWN_STATE)] = f"Unknown Teensy controller state {data.state}"
        return desired

    def _sync_faults(self, desired: Dict[Tuple[int, int], str], now: float) -> None:
        for (index, code), description in list(self._active_faults.items()):
            if (index, code) not in desired:
                self._publish_fault(index, code, description, active=False, now=now)
        for (index, code), description in desired.items():
            if self._active_faults.get((index, code)) != description:
                self._publish_fault(index, code, description, active=True, now=now)
        self._active_faults = dict(desired)

    def _publish_fault(self, index: int, code: int, description: str, active: bool, now: float) -> None:
        msg = MotorFault()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.motor_index = int(index)
        msg.fault_code = int(code)
        msg.code_name = _FAULT_CODE_NAMES.get(code, f"CODE_{code}")
        msg.active = bool(active)
        msg.description = description
        self.fault_pub.publish(msg)

    # ------------------------------------------------------------------ cleanup
    def close(self) -> None:
        """Best-effort safe shutdown. The Teensy watchdog is the final guarantee."""
        if self.serial_port is not None:
            try:
                payload = codec.encode_motor_command(codec.MotorCommandData())
                frame = encode_frame(codec.MSG_MOTOR_COMMAND, self.tx_sequence, payload)
                self.serial_port.write(frame)
            except (serial.SerialException, OSError, codec.PayloadError):
                pass
            try:
                self.serial_port.close()
            except (serial.SerialException, OSError):
                pass
            self.serial_port = None


_FAULT_CODE_NAMES = {
    MotorFault.CODE_DRIVER_UNCONFIGURED: "DRIVER_UNCONFIGURED",
    MotorFault.CODE_DRIVER_FAULT: "DRIVER_FAULT",
    MotorFault.CODE_WATCHDOG: "WATCHDOG",
    MotorFault.CODE_ESTOP: "ESTOP",
    MotorFault.CODE_SERIAL_LINK: "SERIAL_LINK",
    MotorFault.CODE_INVALID_COMMAND: "INVALID_COMMAND",
    MotorFault.CODE_UNKNOWN_STATE: "UNKNOWN_STATE",
}


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = TeensyBridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # pragma: no cover - process-level failure path
        if node is not None:
            node.get_logger().fatal(f"teensy_bridge terminated: {exc}")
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
