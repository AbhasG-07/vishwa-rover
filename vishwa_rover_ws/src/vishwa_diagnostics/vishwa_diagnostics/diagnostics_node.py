"""Rover system diagnostics: CPU, memory, thermal, disk, network, serial, safety and motors."""

from __future__ import annotations

import os
import time
from typing import List, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

from vishwa_common.qos import qos_profile
from vishwa_interfaces.msg import MotorStatus, RoverStatus, SafetyState

from .system_stats import (
    cpu_percent_from_samples,
    read_cpu_times,
    read_disk_percent,
    read_memory_percent,
    read_network_counters,
    read_temperature_c,
)


def _kv(key: str, value) -> KeyValue:
    item = KeyValue()
    item.key = str(key)
    item.value = str(value)
    return item


class DiagnosticsNode(Node):
    def __init__(self) -> None:
        super().__init__("diagnostics_node")
        self.publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 1.0).value)
        self.network_interface = str(self.declare_parameter("network_interface", "eth0").value)
        self.disk_path = str(self.declare_parameter("disk_path", "/").value)
        self.cpu_warn_percent = float(self.declare_parameter("cpu_warn_percent", 85.0).value)
        self.memory_warn_percent = float(self.declare_parameter("memory_warn_percent", 85.0).value)
        self.temperature_warn_c = float(self.declare_parameter("temperature_warn_c", 75.0).value)
        self.disk_warn_percent = float(self.declare_parameter("disk_warn_percent", 90.0).value)
        self.teensy_port = str(self.declare_parameter("teensy_port", "/dev/vishwa-teensy").value)
        self.esp32_port = str(self.declare_parameter("esp32_port", "/dev/vishwa-esp32").value)
        self.safety_timeout_s = float(self.declare_parameter("safety_timeout_s", 2.0).value)
        self.motor_timeout_s = float(self.declare_parameter("motor_timeout_s", 2.0).value)
        self.status_timeout_s = float(self.declare_parameter("status_timeout_s", 5.0).value)
        if self.publish_rate_hz <= 0.0:
            raise RuntimeError("publish_rate_hz must be > 0")

        self.pub = self.create_publisher(DiagnosticArray, "/diagnostics", qos_profile("diagnostics"))
        self.create_subscription(SafetyState, "/rover/safety_state", self._on_safety, qos_profile("state_latched"))
        self.create_subscription(MotorStatus, "/motor/status", self._on_motor, qos_profile("telemetry"))
        self.create_subscription(RoverStatus, "/rover/status", self._on_rover_status, qos_profile("telemetry"))

        self.safety: Optional[SafetyState] = None
        self.safety_time: Optional[float] = None
        self.motor: Optional[MotorStatus] = None
        self.motor_time: Optional[float] = None
        self.rover_status: Optional[RoverStatus] = None
        self.rover_status_time: Optional[float] = None
        self._previous_cpu = read_cpu_times()
        self.create_timer(1.0 / self.publish_rate_hz, self._publish)
        self.get_logger().info(
            f"Rover diagnostics started: rate={self.publish_rate_hz} Hz interface={self.network_interface}"
        )

    def _on_safety(self, msg: SafetyState) -> None:
        self.safety = msg
        self.safety_time = time.monotonic()

    def _on_motor(self, msg: MotorStatus) -> None:
        self.motor = msg
        self.motor_time = time.monotonic()

    def _on_rover_status(self, msg: RoverStatus) -> None:
        self.rover_status = msg
        self.rover_status_time = time.monotonic()

    def _system_status(self, now: float) -> DiagnosticStatus:
        current_cpu = read_cpu_times()
        cpu = cpu_percent_from_samples(self._previous_cpu, current_cpu)
        self._previous_cpu = current_cpu
        memory = read_memory_percent()
        temperature = read_temperature_c()
        disk = read_disk_percent(self.disk_path)
        load = os.getloadavg() if hasattr(os, "getloadavg") else (0.0, 0.0, 0.0)
        level = DiagnosticStatus.OK
        messages: List[str] = []
        if cpu is not None and cpu >= self.cpu_warn_percent:
            level = DiagnosticStatus.WARN
            messages.append(f"CPU {cpu:.1f}% >= {self.cpu_warn_percent:.1f}%")
        if memory is not None and memory >= self.memory_warn_percent:
            level = DiagnosticStatus.WARN
            messages.append(f"memory {memory:.1f}% >= {self.memory_warn_percent:.1f}%")
        if temperature is not None and temperature >= self.temperature_warn_c:
            level = DiagnosticStatus.WARN
            messages.append(f"temperature {temperature:.1f} C >= {self.temperature_warn_c:.1f} C")
        if disk is not None and disk >= self.disk_warn_percent:
            level = DiagnosticStatus.WARN
            messages.append(f"disk {disk:.1f}% >= {self.disk_warn_percent:.1f}%")
        values = [
            _kv("cpu_percent", f"{cpu:.2f}" if cpu is not None else "N/A"),
            _kv("memory_percent", f"{memory:.2f}" if memory is not None else "N/A"),
            _kv("temperature_c", f"{temperature:.2f}" if temperature is not None else "N/A"),
            _kv("disk_used_percent", f"{disk:.2f}" if disk is not None else "N/A"),
            _kv("load1", f"{load[0]:.2f}"),
            _kv("load5", f"{load[1]:.2f}"),
            _kv("load15", f"{load[2]:.2f}"),
        ]
        status = DiagnosticStatus()
        status.level = level
        status.name = "vishwa_rover:system"
        status.hardware_id = "vishwa_rover"
        status.message = "; ".join(messages) if messages else "System resources within thresholds"
        status.values = values
        return status

    def _network_status(self) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = "vishwa_rover:network_interface"
        status.hardware_id = "vishwa_rover"
        counters = read_network_counters(self.network_interface)
        status.values = [_kv("interface", self.network_interface)]
        if counters is None:
            status.level = DiagnosticStatus.WARN
            status.message = f"Network interface '{self.network_interface}' not found (check diagnostics.yaml)"
            return status
        errors = counters["rx_errors"] + counters["tx_errors"]
        dropped = counters["rx_dropped"] + counters["tx_dropped"]
        status.level = DiagnosticStatus.WARN if (errors > 0 or dropped > 0) else DiagnosticStatus.OK
        status.message = (
            f"rx_errors={counters['rx_errors']} tx_errors={counters['tx_errors']} "
            f"rx_dropped={counters['rx_dropped']} tx_dropped={counters['tx_dropped']}"
        )
        status.values.extend(_kv(k, v) for k, v in counters.items())
        return status

    def _serial_status(self) -> DiagnosticStatus:
        teensy = os.path.exists(self.teensy_port)
        esp32 = os.path.exists(self.esp32_port)
        status = DiagnosticStatus()
        status.name = "vishwa_rover:serial_devices"
        status.hardware_id = "vishwa_rover"
        status.level = DiagnosticStatus.OK if (teensy and esp32) else DiagnosticStatus.WARN
        status.message = (
            "Both serial device nodes exist (link health is reported by safety status)"
            if (teensy and esp32)
            else "One or more serial device nodes are missing; check udev rules and USB connections"
        )
        status.values = [
            _kv("teensy_port", self.teensy_port),
            _kv("teensy_present", teensy),
            _kv("esp32_port", self.esp32_port),
            _kv("esp32_present", esp32),
        ]
        return status

    def _safety_status(self, now: float) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = "vishwa_rover:safety"
        status.hardware_id = "vishwa_rover"
        if self.safety is None or self.safety_time is None:
            status.level = DiagnosticStatus.WARN
            status.message = "No /rover/safety_state received yet"
            return status
        age = now - self.safety_time
        snap = self.safety
        status.values = [
            _kv("age_s", f"{age:.2f}"),
            _kv("estop_latched", snap.estop_latched),
            _kv("estop_source", snap.estop_source),
            _kv("estop_reason", snap.estop_reason),
            _kv("motion_allowed", snap.motion_allowed),
            _kv("hardware_ok", snap.hardware_ok),
            _kv("base_link_ok", snap.base_link_ok),
            _kv("teensy_link_ok", snap.teensy_link_ok),
            _kv("esp32_link_ok", snap.esp32_link_ok),
            _kv("motor_controller_ok", snap.motor_controller_ok),
        ]
        if age > self.safety_timeout_s:
            status.level = DiagnosticStatus.ERROR
            status.message = f"Safety state is stale ({age:.1f}s)"
        elif snap.estop_latched:
            status.level = DiagnosticStatus.ERROR
            status.message = f"Emergency stop latched: {snap.estop_source}: {snap.estop_reason}"
        elif not snap.motion_allowed:
            status.level = DiagnosticStatus.WARN
            status.message = "Motion not allowed (waiting for base/hardware links or safe stop)"
        else:
            status.level = DiagnosticStatus.OK
            status.message = "Safety healthy; motion allowed"
        return status

    def _motor_status(self, now: float) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = "vishwa_rover:motors"
        status.hardware_id = "vishwa_rover"
        if self.motor is None or self.motor_time is None:
            status.level = DiagnosticStatus.WARN
            status.message = "No Teensy motor status received yet"
            return status
        age = now - self.motor_time
        snap = self.motor
        status.values = [
            _kv("age_s", f"{age:.2f}"),
            _kv("state", snap.state),
            _kv("state_name", snap.state_name),
            _kv("enabled_mask", f"0x{snap.enabled_mask:02X}"),
            _kv("fault_mask", f"0x{snap.fault_mask:02X}"),
            _kv("configured_mask", f"0x{snap.configured_mask:02X}"),
            _kv("command_age_ms", snap.command_age_ms),
            _kv("watchdog_remaining_ms", snap.watchdog_remaining_ms),
            _kv("consecutive_errors", snap.consecutive_errors),
        ]
        if age > self.motor_timeout_s or snap.state == MotorStatus.STATE_OFFLINE:
            status.level = DiagnosticStatus.ERROR
            status.message = "Teensy motor telemetry is offline/stale"
        elif snap.state == MotorStatus.STATE_ACTIVE:
            status.level = DiagnosticStatus.OK
            status.message = "Teensy ACTIVE"
        elif snap.state == MotorStatus.STATE_BOOT_SAFE:
            status.level = DiagnosticStatus.WARN
            status.message = "Teensy in BOOT_SAFE (waiting for zero command / reset)"
        else:
            status.level = DiagnosticStatus.ERROR
            status.message = f"Teensy latched/fault state: {snap.state_name}"
        return status

    def _science_status(self, now: float) -> DiagnosticStatus:
        status = DiagnosticStatus()
        status.name = "vishwa_rover:science"
        status.hardware_id = "vishwa_rover"
        if self.rover_status is None or self.rover_status_time is None:
            status.level = DiagnosticStatus.WARN
            status.message = "No /rover/status received yet"
            return status
        age = now - self.rover_status_time
        snap = self.rover_status
        status.values = [
            _kv("age_s", f"{age:.2f}"),
            _kv("esp32_link_ok", snap.esp32_link_ok),
            _kv("pump_on_mask", f"0x{snap.pump_on_mask:02X}"),
            _kv("pump_fault_mask", f"0x{snap.pump_fault_mask:02X}"),
        ]
        if age > self.status_timeout_s:
            status.level = DiagnosticStatus.WARN
            status.message = "Rover status is stale"
        elif not snap.esp32_link_ok:
            status.level = DiagnosticStatus.ERROR
            status.message = "ESP32 science link is down; pumps must be OFF"
        elif snap.pump_fault_mask:
            status.level = DiagnosticStatus.WARN
            status.message = f"One or more pump channels are unconfigured/faulted (mask 0x{snap.pump_fault_mask:02X})"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"ESP32 link OK; pumps on mask 0x{snap.pump_on_mask:02X}"
        return status

    def _publish(self) -> None:
        now = time.monotonic()
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [
            self._system_status(now),
            self._network_status(),
            self._serial_status(),
            self._safety_status(now),
            self._motor_status(now),
            self._science_status(now),
        ]
        self.pub.publish(array)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = DiagnosticsNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f"diagnostics_node terminated: {exc}")
        else:
            print(f"diagnostics_node failed to start: {exc}")
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
