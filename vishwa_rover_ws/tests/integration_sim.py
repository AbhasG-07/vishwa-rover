#!/usr/bin/env python3
"""End-to-end rover simulation integration test (no physical hardware).

What it does:
  * Creates two PTY-backed fake microcontrollers speaking the real serial
    protocols: FakeTeensy (drive) and FakeEsp32 (science).
  * Copies the rover/base configuration to a temp directory, marks it VERIFIED
    and points the serial bridges at the PTY symlinks.
  * Starts a local Fast DDS Discovery Server, the rover launch, and the base
    launch (teleop disabled; this script emulates the base heartbeat/cmd_vel).
  * Exercises: link discovery, motion + encoder odometry, pump/servo commands,
    E-stop latching, confirmed reset, base-link loss latch, science reset.

Run via tests/run_integration_sim.sh from the rover workspace.
"""

from __future__ import annotations

import os
import pty
import queue
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import tty
from pathlib import Path
from typing import Callable, Dict, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from vishwa_common.protocol import Frame, FrameParser, encode_frame
from vishwa_common.qos import qos_profile
from vishwa_esp32_bridge import codec as esp_codec
from vishwa_interfaces.msg import (
    EmergencyStop,
    EmergencyStopRequest,
    Heartbeat,
    MotorStatus,
    RoverStatus,
    SafetyState,
    SciencePumpCommand,
    SciencePumpStatus,
    ScienceServoCommand,
    ScienceServoStatus,
    WheelCommand,
    WheelFeedback,
)
from vishwa_interfaces.srv import ResetEmergencyStop, ResetScience
from vishwa_teensy_bridge import codec as teen_codec

HOME = Path.home()
ROVER_WS = HOME / "vishwa_rover_ws"
BASE_WS = HOME / "vishwa_base_ws"
SIM_DIR = Path(tempfile.mkdtemp(prefix="vishwa_sim_"))
PROFILE_ROVER = "/tmp/vishwa_sim_rover.xml"
PROFILE_BASE = "/tmp/vishwa_sim_base.xml"
LINK_TEENSY = "/tmp/vishwa_sim_teensy"
LINK_ESP32 = "/tmp/vishwa_sim_esp32"
DISCOVERY_PORT = 11811
DOMAIN_ID = 25
PASSED: list = []


def log(message: str) -> None:
    print(f"[sim {time.strftime('%H:%M:%S')}] {message}", flush=True)


def check(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)
    PASSED.append(message)


class PtyDevice(threading.Thread):
    def __init__(self, link_path: str) -> None:
        super().__init__(daemon=True)
        self.link_path = link_path
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        self.slave_name = os.ttyname(self.slave)
        try:
            os.unlink(link_path)
        except FileNotFoundError:
            pass
        os.symlink(self.slave_name, link_path)
        self.parser = FrameParser()
        self.tx_sequence = 0
        self.stop_event = threading.Event()
        self.lock = threading.RLock()

    def close(self) -> None:
        self.stop_event.set()
        self.join(timeout=2.0)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            os.unlink(self.link_path)
        except FileNotFoundError:
            pass

    def send(self, msg_type: int, payload: bytes) -> None:
        frame = encode_frame(msg_type, self.tx_sequence, payload)
        self.tx_sequence = (self.tx_sequence + 1) & 0xFFFF
        try:
            os.write(self.master, frame)
        except (BlockingIOError, OSError):
            pass

    def read_frames(self) -> list:
        frames = []
        while True:
            try:
                data = os.read(self.master, 512)
            except BlockingIOError:
                break
            except OSError:
                break
            if not data:
                break
            frames.extend(self.parser.feed(data))
        return frames

    def run(self) -> None:
        while not self.stop_event.is_set():
            now = time.monotonic()
            for frame in self.read_frames():
                self.handle(frame, now)
            self.step(time.monotonic())
            time.sleep(0.003)

    def handle(self, frame: Frame, now: float) -> None:  # pragma: no cover - interface
        raise NotImplementedError

    def step(self, now: float) -> None:  # pragma: no cover - interface
        raise NotImplementedError


class FakeTeensy(PtyDevice):
    def __init__(self, link_path: str) -> None:
        super().__init__(link_path)
        self.state = teen_codec.STATE_BOOT_SAFE
        self.estop_latched = False
        self.watchdog_latched = False
        self.armed = False
        self.link_ever_seen = False
        self.last_valid = 0.0
        self.last_command = 0.0
        self.last_good_seq = 0
        self.command = teen_codec.MotorCommandData()
        self.measured_rpm = [0.0] * 6
        self.counts = [0] * 6
        self.applied_duty = [0] * 6
        self.enabled_mask = 0
        self.last_feedback = 0.0
        self.last_status = 0.0
        self.last_heartbeat = 0.0
        self.command_seen_count = 0
        self.estop_seen_count = 0

    def _latch(self, which: str) -> None:
        if which == "estop":
            self.estop_latched = True
        else:
            self.watchdog_latched = True
        self.armed = False
        self.command = teen_codec.MotorCommandData()
        self.enabled_mask = 0
        self.measured_rpm = [0.0] * 6
        self.applied_duty = [0] * 6

    def _derive_state(self) -> None:
        if self.estop_latched:
            self.state = teen_codec.STATE_ESTOP_LATCHED
        elif self.watchdog_latched:
            self.state = teen_codec.STATE_WATCHDOG_LATCHED
        elif self.armed:
            self.state = teen_codec.STATE_ACTIVE
        else:
            self.state = teen_codec.STATE_BOOT_SAFE

    def handle(self, frame: Frame, now: float) -> None:
        try:
            if frame.msg_type == teen_codec.MSG_MOTOR_COMMAND:
                cmd = teen_codec.decode_motor_command(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                self.last_good_seq = frame.sequence
                self.last_command = now
                self.command_seen_count += 1
                if self.estop_latched or self.watchdog_latched:
                    return
                if not self.armed:
                    all_zero = cmd.enable_mask == 0 and all(
                        v == 0 for v in cmd.target_rpm + cmd.duty_permille
                    )
                    if all_zero:
                        self.command = cmd
                        self.armed = True
                        self._derive_state()
                    return
                self.command = cmd
            elif frame.msg_type == teen_codec.MSG_EMERGENCY_STOP:
                engage = teen_codec.decode_emergency_stop(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                if engage:
                    self.estop_seen_count += 1
                    self._latch("estop")
                    self._derive_state()
            elif frame.msg_type == teen_codec.MSG_RESET_FAULT:
                clear_estop, clear_faults = teen_codec.decode_reset_fault(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                if clear_estop:
                    self.estop_latched = False
                if clear_faults:
                    self.watchdog_latched = False
                self.armed = False
                self.command = teen_codec.MotorCommandData()
                self.enabled_mask = 0
                self.measured_rpm = [0.0] * 6
                self.applied_duty = [0] * 6
                self._derive_state()
            elif frame.msg_type == teen_codec.MSG_HEARTBEAT:
                teen_codec.decode_heartbeat(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
            elif frame.msg_type == teen_codec.MSG_CONFIGURATION:
                teen_codec.decode_configuration(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                self.last_status = 0.0  # send status immediately
        except teen_codec.PayloadError:
            pass

    def _update_motion(self, now: float, dt: float) -> None:
        if not self.armed or self.estop_latched or self.watchdog_latched:
            self.enabled_mask = 0
            self.measured_rpm = [0.0] * 6
            self.applied_duty = [0] * 6
            return
        self.enabled_mask = self.command.enable_mask
        for i in range(6):
            if self.enabled_mask & (1 << i):
                rpm = int(self.command.target_rpm[i])
                self.measured_rpm[i] = float(rpm)
                self.applied_duty[i] = int(self.command.duty_permille[i])
                self.counts[i] += int(round(rpm / 60.0 * 1024.0 * dt))
            else:
                self.measured_rpm[i] = 0.0
                self.applied_duty[i] = 0

    def step(self, now: float) -> None:
        with self.lock:
            if self.link_ever_seen and not self.estop_latched and not self.watchdog_latched:
                if (now - self.last_valid) > 0.25:
                    self._latch("watchdog")
                    self._derive_state()
                elif self.armed and (now - self.last_command) > 0.15:
                    self._latch("watchdog")
                    self._derive_state()
            dt = 1.0 / 20.0 if self.last_feedback == 0.0 else max(0.0, now - self.last_feedback)
            self._update_motion(now, dt)
            if now - self.last_feedback >= 0.05:
                self.last_feedback = now
                payload = teen_codec.encode_motor_feedback(
                    teen_codec.MotorFeedbackData(
                        timestamp_ms=int(now * 1000.0) & 0xFFFFFFFF,
                        measured_rpm=[int(round(v)) for v in self.measured_rpm],
                        encoder_counts=[int(v) for v in self.counts],
                        applied_duty_permille=[int(v) for v in self.applied_duty],
                        encoder_valid_mask=0x3F,
                        enabled_mask=self.enabled_mask,
                    )
                )
                self.send(teen_codec.MSG_MOTOR_FEEDBACK, payload)
            if now - self.last_status >= 0.1:
                self.last_status = now
                fault_mask = 0
                if self.watchdog_latched:
                    fault_mask |= teen_codec.FAULT_WATCHDOG
                if self.estop_latched:
                    fault_mask |= teen_codec.FAULT_ESTOP
                remaining = 0
                if self.link_ever_seen:
                    remaining = int(max(0.0, 250.0 - (now - self.last_valid) * 1000.0))
                payload = teen_codec.encode_motor_status(
                    teen_codec.MotorStatusData(
                        uptime_ms=int(now * 1000.0) & 0xFFFFFFFF,
                        state=self.state,
                        enabled_mask=self.enabled_mask,
                        fault_mask=fault_mask,
                        configured_mask=0x3F,
                        command_age_ms=int(min(65535, max(0.0, (now - self.last_command) * 1000.0))),
                        watchdog_timeout_ms=250,
                        command_timeout_ms=150,
                        consecutive_errors=0,
                        last_good_seq=self.last_good_seq,
                        watchdog_remaining_ms=min(65535, remaining),
                    )
                )
                self.send(teen_codec.MSG_MOTOR_STATUS, payload)
            if now - self.last_heartbeat >= 0.2:
                self.last_heartbeat = now
                self.send(
                    teen_codec.MSG_HEARTBEAT,
                    teen_codec.encode_heartbeat(int(now * 1000.0) & 0xFFFFFFFF, self.state),
                )


class FakeEsp32(PtyDevice):
    PRESETS = [45.0, 90.0, 135.0]
    SAFE = 90.0

    def __init__(self, link_path: str) -> None:
        super().__init__(link_path)
        self.active = False
        self.estop_latched = False
        self.watchdog_latched = False
        self.link_ever_seen = False
        self.last_valid = 0.0
        self.pumps_on = 0
        self.servo_targets = [self.SAFE] * 3
        self.servo_positions = [self.SAFE] * 3
        self.attached_mask = 0x07
        self.last_status = 0.0
        self.last_servo_update = time.monotonic()

    def _state(self) -> int:
        if self.estop_latched:
            return esp_codec.STATE_ESTOP_LATCHED
        if self.watchdog_latched:
            return esp_codec.STATE_WATCHDOG_LATCHED
        return esp_codec.STATE_ACTIVE if self.active else esp_codec.STATE_BOOT_SAFE

    def _go_safe(self) -> None:
        self.pumps_on = 0
        self.servo_targets = [self.SAFE] * 3
        self.attached_mask = 0x07

    def _servo_indices(self, servo_id: int) -> list:
        if servo_id == 0:
            return [0, 1, 2]
        return [servo_id - 1]

    def handle(self, frame: Frame, now: float) -> None:
        try:
            if frame.msg_type == esp_codec.MSG_SERVO_COMMAND:
                cmd = esp_codec.decode_servo_command(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                if self._state() != esp_codec.STATE_ACTIVE:
                    return
                for index in self._servo_indices(cmd.servo_id):
                    if cmd.command == esp_codec.SERVO_CMD_DIRECT_ANGLE:
                        angle = cmd.angle_cdeg / 100.0
                        if 0.0 <= angle <= 180.0:
                            self.servo_targets[index] = angle
                            self.attached_mask |= 1 << index
                    elif cmd.command in (1, 2, 3):
                        self.servo_targets[index] = self.PRESETS[cmd.command - 1]
                        self.attached_mask |= 1 << index
                    elif cmd.command == esp_codec.SERVO_CMD_HOLD:
                        self.servo_targets[index] = self.servo_positions[index]
                    elif cmd.command == esp_codec.SERVO_CMD_DETACH:
                        self.attached_mask &= ~(1 << index)
                    elif cmd.command == esp_codec.SERVO_CMD_SAFE:
                        self.servo_targets[index] = self.SAFE
                        self.attached_mask |= 1 << index
            elif frame.msg_type == esp_codec.MSG_PUMP_COMMAND:
                cmd = esp_codec.decode_pump_command(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                if self._state() != esp_codec.STATE_ACTIVE:
                    return
                if cmd.action == esp_codec.PUMP_ACTION_ALL_OFF:
                    self.pumps_on = 0
                elif 1 <= cmd.pump_id <= 5:
                    bit = 1 << (cmd.pump_id - 1)
                    if cmd.action == esp_codec.PUMP_ACTION_ON:
                        self.pumps_on |= bit
                    elif cmd.action == esp_codec.PUMP_ACTION_OFF:
                        self.pumps_on &= ~bit
            elif frame.msg_type == esp_codec.MSG_EMERGENCY_STOP:
                engage = esp_codec.decode_emergency_stop(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                if engage:
                    self.estop_latched = True
                    self.active = False
                    self._go_safe()
            elif frame.msg_type == esp_codec.MSG_RESET_FAULT:
                clear_estop, clear_faults = esp_codec.decode_reset_fault(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
                if clear_estop:
                    self.estop_latched = False
                if clear_faults:
                    self.watchdog_latched = False
                self._go_safe()
                # Firmware leaves BOOT_SAFE/ESTOP -> ACTIVE after a reset, but
                # never restores pump outputs.
                if not self.estop_latched and not self.watchdog_latched:
                    self.active = True
            elif frame.msg_type == esp_codec.MSG_HEARTBEAT:
                esp_codec.decode_heartbeat(frame.payload)
                self.link_ever_seen = True
                self.last_valid = now
        except esp_codec.PayloadError:
            pass

    def step(self, now: float) -> None:
        with self.lock:
            if self.link_ever_seen and not self.watchdog_latched and not self.estop_latched:
                if now - self.last_valid > 0.5:
                    self.watchdog_latched = True
                    self.active = False
                    self._go_safe()
            dt = max(0.0, now - self.last_servo_update)
            self.last_servo_update = now
            for i in range(3):
                if not (self.attached_mask & (1 << i)):
                    continue
                delta = self.servo_targets[i] - self.servo_positions[i]
                step = 240.0 * dt
                if abs(delta) <= step:
                    self.servo_positions[i] = self.servo_targets[i]
                else:
                    self.servo_positions[i] += step if delta > 0 else -step
            if now - self.last_status >= 0.1:
                self.last_status = now
                # ServoState values: UNKNOWN=0, AT_TARGET=1, MOVING=2, DETACHED=3, UNCONFIGURED=4
                states = []
                for i in range(3):
                    if not (self.attached_mask & (1 << i)):
                        states.append(3)
                    elif abs(self.servo_targets[i] - self.servo_positions[i]) > 0.05:
                        states.append(2)
                    else:
                        states.append(1)
                self.send(
                    esp_codec.MSG_SERVO_STATUS,
                    esp_codec.encode_servo_status(
                        esp_codec.ServoStatusData(
                            timestamp_ms=int(now * 1000.0) & 0xFFFFFFFF,
                            position_deg=[float(v) for v in self.servo_positions],
                            target_deg=[float(v) for v in self.servo_targets],
                            state=states,
                            attached_mask=self.attached_mask,
                            fault_mask=0,
                        )
                    ),
                )
                self.send(
                    esp_codec.MSG_PUMP_STATUS,
                    esp_codec.encode_pump_status(
                        esp_codec.PumpStatusData(
                            timestamp_ms=int(now * 1000.0) & 0xFFFFFFFF,
                            on_mask=self.pumps_on,
                            relay_mask=self.pumps_on,
                            fault_mask=0,
                            configured_mask=0x1F,
                            state=self._state(),
                            estop_latched=self.estop_latched,
                            watchdog_latched=self.watchdog_latched,
                        )
                    ),
                )


class Harness(Node):
    WATCHED = {
        "rover_status": ("/rover/status", RoverStatus, "telemetry"),
        "estop": ("/rover/emergency_stop", EmergencyStop, "state_latched"),
        "safety": ("/rover/safety_state", SafetyState, "state_latched"),
        "wheel_cmd": ("/wheel/commands", WheelCommand, "command_latest"),
        "feedback": ("/wheel/feedback", WheelFeedback, "telemetry"),
        "motor_status": ("/motor/status", MotorStatus, "telemetry"),
        "pump_status": ("/science/pump_status", SciencePumpStatus, "telemetry"),
        "servo_status": ("/science/servo_status", ScienceServoStatus, "telemetry"),
    }

    def __init__(self) -> None:
        super().__init__("sim_harness")
        self.messages: Dict[str, object] = {}
        self.times: Dict[str, float] = {}
        for name, (topic, msg_type, qos_name) in self.WATCHED.items():
            self.create_subscription(
                msg_type, topic, lambda msg, key=name: self._store(key, msg), qos_profile(qos_name)
            )
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", qos_profile("command_latest"))
        self.estop_req_pub = self.create_publisher(
            EmergencyStopRequest, "/safety/emergency_stop_request", qos_profile("command_burst")
        )
        self.servo_pub = self.create_publisher(
            ScienceServoCommand, "/science/servo_command", qos_profile("command_burst")
        )
        self.pump_pub = self.create_publisher(
            SciencePumpCommand, "/science/pump_command", qos_profile("command_burst")
        )
        self.reset_estop_client = self.create_client(ResetEmergencyStop, "/rover/reset_emergency_stop")
        self.reset_science_client = self.create_client(ResetScience, "/science/reset_safe_state")
        self.hb_pub = self.create_publisher(Heartbeat, "/base/heartbeat", qos_profile("heartbeat"))
        self._science_seq = 0
        self.base_active = False
        self._hb_sequence = 0
        self._last_hb = 0.0

    def _maybe_heartbeat(self, now: float) -> None:
        if not self.base_active or (now - self._last_hb) < 0.1:
            return
        self._last_hb = now
        msg = Heartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.source = "sim_base_link"
        msg.sequence = self._hb_sequence
        self._hb_sequence += 1
        msg.state = Heartbeat.RUNNING
        self.hb_pub.publish(msg)

    def pump(self, timeout: float = 0.02) -> None:
        """Service heartbeat + spin the harness node once (single-threaded executor)."""
        self._maybe_heartbeat(time.monotonic())
        rclpy.spin_once(self, timeout_sec=max(0.0, timeout))
        self._maybe_heartbeat(time.monotonic())

    def _store(self, key: str, msg) -> None:
        self.messages[key] = msg
        self.times[key] = time.monotonic()

    def msg(self, key: str):
        return self.messages.get(key)

    def age(self, key: str) -> float:
        return time.monotonic() - self.times.get(key, 0.0)

    def wait(self, condition: Callable[[], bool], timeout: float, description: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.pump(0.02)
            if condition():
                return
        snap = {
            "rover": None if self.msg("rover_status") is None else (self.msg("rover_status").state, self.msg("rover_status").estop_latched),
            "safety": None if self.msg("safety") is None else (self.msg("safety").hardware_ok, self.msg("safety").motion_allowed),
            "estop": None if self.msg("estop") is None else (self.msg("estop").latched, self.msg("estop").source, self.msg("estop").reason),
            "motor": None if self.msg("motor_status") is None else (self.msg("motor_status").state_name, self.msg("motor_status").fault_mask),
            "pump": None if self.msg("pump_status") is None else (self.msg("pump_status").esp32_state, self.msg("pump_status").on_mask),
        }
        raise AssertionError(f"Timeout waiting for {description}; snapshot={snap}")

    def publish_cmd(self, linear: float, angular: float = 0.0) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def send_pump(self, pump_id: int, action: int) -> None:
        msg = SciencePumpCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.sequence = self._science_seq
        self._science_seq += 1
        msg.pump_id = int(pump_id)
        msg.action = int(action)
        self.pump_pub.publish(msg)

    def send_servo(self, servo_id: int, command: int) -> None:
        msg = ScienceServoCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.sequence = self._science_seq
        self._science_seq += 1
        msg.servo_id = int(servo_id)
        msg.command = int(command)
        msg.angle_deg = 0.0
        self.servo_pub.publish(msg)

    def send_estop_request(self, reason: str) -> None:
        msg = EmergencyStopRequest()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.engage = True
        msg.source = "sim_base"
        msg.reason = reason
        msg.sequence = 0
        self.estop_req_pub.publish(msg)

    def call(self, client, request, timeout: float = 8.0):
        deadline = time.monotonic() + timeout
        while not client.service_is_ready():
            if time.monotonic() > deadline:
                raise AssertionError(f"Service {client.srv_name} not available")
            self.pump(0.05)
        future = client.call_async(request)
        while not future.done():
            if time.monotonic() > deadline:
                raise AssertionError(f"Service {client.srv_name} call timed out")
            self.pump(0.05)
        return future.result()


def prepare_configs() -> tuple:
    rover_cfg = SIM_DIR / "rover_config"
    base_cfg = SIM_DIR / "base_config"
    shutil.copytree(ROVER_WS / "src/vishwa_rover_bringup/config", rover_cfg)
    shutil.copytree(BASE_WS / "src/vishwa_base_bringup/config", base_cfg)

    import yaml

    def edit(path: Path, mutate) -> None:
        doc = yaml.safe_load(path.read_text())
        mutate(doc)
        path.write_text(yaml.safe_dump(doc, sort_keys=False))

    edit(rover_cfg / "metadata.yaml", lambda d: d.__setitem__("config_status", "VERIFIED"))
    edit(rover_cfg / "teensy_bridge.yaml", lambda d: d["teensy_bridge"]["ros__parameters"].update(port=LINK_TEENSY, reconnect_interval_s=0.2))
    edit(rover_cfg / "esp32_bridge.yaml", lambda d: d["esp32_bridge"]["ros__parameters"].update(port=LINK_ESP32, reconnect_interval_s=0.2))
    edit(
        rover_cfg / "diagnostics.yaml",
        lambda d: d["diagnostics_node"]["ros__parameters"].update(teensy_port=LINK_TEENSY, esp32_port=LINK_ESP32),
    )
    for name in ("front", "rear"):
        # Avoid a 0.5 s TCP timeout every second in the camera status workers;
        # the camera status topics are still exercised as DISABLED.
        edit(rover_cfg / "cameras" / f"{name}.yaml", lambda d: d["camera"].__setitem__("enabled", False))

    edit(base_cfg / "metadata.yaml", lambda d: d.__setitem__("config_status", "VERIFIED"))
    for name in ("front", "rear"):
        edit(base_cfg / "cameras" / f"{name}.yaml", lambda d: d["camera"].__setitem__("rtsp_path", f"/sim/{name}"))
    def diag(d):
        p = d["diagnostics_node"]["ros__parameters"]
        p.update(
            rover_host="127.0.0.1",
            rover_radio_host="127.0.0.1",
            base_radio_host="127.0.0.1",
            camera_front_host="127.0.0.1",
            camera_rear_host="127.0.0.1",
        )
    edit(base_cfg / "diagnostics.yaml", diag)
    return rover_cfg, base_cfg


def launch_rover(config_dir: Path) -> subprocess.Popen:
    env = os.environ.copy()
    log_file = open(SIM_DIR / "rover_launch.log", "w")
    return subprocess.Popen(
        [
            "ros2", "launch", "vishwa_rover_bringup", "rover.launch.py",
            f"config_dir:={config_dir}",
        ],
        env=env,
        stdout=log_file,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def launch_base(config_dir: Path) -> subprocess.Popen:
    script = (
        "source /opt/ros/humble/setup.bash; "
        f"source {BASE_WS}/install/setup.bash; "
        "export VISHWA_LOCAL_IP=127.0.0.1 VISHWA_DISCOVERY_SERVER_IP=127.0.0.1 "
        f"VISHWA_FASTDDS_PROFILE={PROFILE_BASE}; "
        f"source {BASE_WS}/install/vishwa_base_bringup/lib/vishwa_base_bringup/setup_env.sh >/dev/null 2>&1; "
        "exec ros2 launch vishwa_base_bringup base.launch.py "
        f"config_dir:={config_dir} enable_teleop:=false enable_dashboard:=true "
        "enable_camera_viewer:=true enable_diagnostics:=true"
    )
    log_file = open(SIM_DIR / "base_launch.log", "w")
    return subprocess.Popen(
        ["bash", "-c", script],
        env=os.environ.copy(),
        stdout=log_file,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )


def stop_process(proc: Optional[subprocess.Popen], name: str) -> None:
    if proc is None or proc.poll() is not None:
        return
    log(f"Stopping {name} (pid {proc.pid})...")
    try:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=12.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=4.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
    except ProcessLookupError:
        pass


def main() -> int:
    log(f"Simulation directory: {SIM_DIR}")
    if not Path(PROFILE_ROVER).is_file() or not Path(PROFILE_BASE).is_file():
        log("Local profiles missing; expected env set by tests/run_integration_sim.sh")
        return 2
    rover_cfg, base_cfg = prepare_configs()

    teensy = FakeTeensy(LINK_TEENSY)
    esp32 = FakeEsp32(LINK_ESP32)
    teensy.start()
    esp32.start()

    discovery = None
    rover_proc = None
    base_proc = None
    rclpy.init()
    harness = Harness()
    rc = 1
    try:
        disc_log = open(SIM_DIR / "discovery.log", "w")
        # /opt/ros/humble/bin/fastdds is a tiny shell wrapper without a shebang,
        # so execute it through bash explicitly.
        discovery = subprocess.Popen(
            ["bash", shutil.which("fastdds") or "/opt/ros/humble/bin/fastdds", "discovery", "-i", "0", "-l", "127.0.0.1", "-p", str(DISCOVERY_PORT)],
            stdout=disc_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        time.sleep(1.0)
        if discovery.poll() is not None:
            raise RuntimeError("Discovery Server failed to start (port 11811 already in use?)")
        rover_proc = launch_rover(rover_cfg)
        time.sleep(1.0)
        harness.wait(lambda: harness.msg("rover_status") is not None, 15.0, "first /rover/status")
        harness.wait(
            lambda: harness.msg("safety") is not None
            and harness.msg("safety").teensy_link_ok
            and harness.msg("safety").esp32_link_ok
            and harness.msg("safety").motor_controller_ok,
            12.0,
            "rover hardware links healthy (Teensy, ESP32, motor_controller)",
        )
        check(not harness.msg("safety").motion_allowed, "Motion stays disabled before any base heartbeat")
        check(harness.msg("rover_status").state == "WAITING_FOR_BASE", "Rover reports WAITING_FOR_BASE without base heartbeat")
        log("STEP 1 PASS: bridge links up, rover safely waiting for base heartbeat")

        base_proc = launch_base(base_cfg)
        harness.base_active = True
        harness.wait(
            lambda: harness.msg("rover_status") is not None and harness.msg("rover_status").state == "READY",
            12.0,
            "rover READY after base heartbeat starts",
        )
        check(harness.msg("safety").motion_allowed, "Motion allowed with healthy links and base heartbeat")
        check(harness.msg("motor_status").state_name == "ACTIVE", "Fake Teensy armed ACTIVE after bridge zero command")
        log("STEP 2 PASS: base heartbeat accepted, rover READY, Teensy ACTIVE")

        # ---- Motion, wheel commands, feedback, odometry ----
        saw_nonzero_cmd = False
        max_rpm = 0.0
        for _ in range(40):  # 2.0 s at 20 Hz
            harness.publish_cmd(0.2, 0.0)
            harness.pump(0.0)
            cmd = harness.msg("wheel_cmd")
            if cmd is not None and cmd.enable_mask == 0x3F and abs(cmd.target_rpm[0]) > 10.0:
                saw_nonzero_cmd = True
            fb = harness.msg("feedback")
            if fb is not None and fb.encoder_valid_mask == 0x3F:
                max_rpm = max(max_rpm, max(fb.measured_rpm))
            time.sleep(0.05)
        for _ in range(12):  # command zero for 0.6 s (deadman release equivalent)
            harness.publish_cmd(0.0, 0.0)
            harness.pump(0.0)
            time.sleep(0.05)
        for _ in range(3):
            harness.pump(0.05)
        harness.wait(lambda: harness.age("rover_status") < 1.0, 2.0, "fresh rover status")
        check(saw_nonzero_cmd, "Motor controller published non-zero six-wheel command for /cmd_vel forward")
        check(max_rpm > 15.0, f"Teensy feedback contains measured wheel RPM (max={max_rpm:.1f})")
        cmd = harness.msg("wheel_cmd")
        check(cmd is not None and cmd.enable_mask == 0, "Zero /cmd_vel immediately disables all wheel commands")
        # Odometry topic was observed in RViz-compatible form during motion; we
        # verify via a dedicated temporary subscription because odometry is not
        # in the main watch list.
        from nav_msgs.msg import Odometry

        odom_holder = {"max_x": 0.0, "count": 0}
        odom_sub = harness.create_subscription(
            Odometry,
            "/wheel/odometry",
            lambda m: (odom_holder.__setitem__("count", odom_holder["count"] + 1),
                       odom_holder.__setitem__("max_x", max(odom_holder["max_x"], m.pose.pose.position.x))),
            qos_profile("telemetry"),
        )
        # Drive again briefly while listening for odometry.
        for _ in range(30):
            harness.publish_cmd(0.2, 0.0)
            harness.pump(0.0)
            time.sleep(0.05)
        for _ in range(10):
            harness.publish_cmd(0.0, 0.0)
            harness.pump(0.0)
            time.sleep(0.05)
        for _ in range(3):
            harness.pump(0.05)
        harness.wait(lambda: odom_holder["count"] >= 5, 5.0, "at least five /wheel/odometry messages")
        harness.destroy_subscription(odom_sub)
        check(odom_holder["max_x"] > 0.05,
              f"Encoder odometry integrates forward motion (messages={odom_holder['count']}, max_x={odom_holder['max_x']:.3f} m)")
        log("STEP 3 PASS: motion commands, Teensy feedback and encoder odometry work")

        # ---- Science pumps & servos ----
        harness.send_pump(2, SciencePumpCommand.ACTION_ON)
        harness.wait(lambda: harness.msg("pump_status") is not None and (harness.msg("pump_status").on_mask & 0x02), 5.0, "pump 2 ON feedback")
        check((esp32.pumps_on & 0x02) != 0, "Fake ESP32 relay output for pump 2 is ON")
        harness.send_pump(2, SciencePumpCommand.ACTION_OFF)
        harness.wait(lambda: harness.msg("pump_status") is not None and not (harness.msg("pump_status").on_mask & 0x02), 5.0, "pump 2 OFF feedback")
        check((esp32.pumps_on & 0x02) == 0, "Fake ESP32 relay output for pump 2 is OFF")

        harness.send_servo(3, ScienceServoCommand.PRESET_3)
        harness.wait(
            lambda: harness.msg("servo_status") is not None
            and abs(harness.msg("servo_status").target_deg[2] - 135.0) < 0.01,
            5.0,
            "servo 3 preset 3 target = 135 deg",
        )
        harness.wait(
            lambda: harness.msg("servo_status") is not None
            and abs(harness.msg("servo_status").position_deg[2] - 135.0) < 0.2,
            5.0,
            "servo 3 reaches 135 deg",
        )
        check(abs(esp32.servo_positions[2] - 135.0) < 0.2, "Fake ESP32 servo 3 moved to 135 deg via non-blocking slew")
        # Invalid direct angle outside limits must be rejected by science_controller.
        before = list(esp32.servo_targets)
        harness.send_servo(1, ScienceServoCommand.DIRECT_ANGLE)
        msg = ScienceServoCommand()
        msg.servo_id = 1
        msg.command = ScienceServoCommand.DIRECT_ANGLE
        msg.angle_deg = 179.0  # configured max is 170 deg
        harness.servo_pub.publish(msg)
        for _ in range(6):
            harness.pump(0.05)
        check(esp32.servo_targets == before, "Out-of-limit direct servo angle is rejected and never reaches ESP32")
        log("STEP 4 PASS: pump feedback tracking, servo presets and invalid-angle rejection work")

        # ---- Emergency stop latch across all layers ----
        harness.send_pump(4, SciencePumpCommand.ACTION_ON)
        harness.wait(lambda: harness.msg("pump_status") is not None and (harness.msg("pump_status").on_mask & 0x08), 5.0, "pump 4 ON before E-stop")
        harness.send_estop_request("integration test emergency stop")
        harness.wait(lambda: harness.msg("estop") is not None and harness.msg("estop").latched, 4.0, "emergency stop latch")
        check(harness.msg("estop").source == "sim_base", "E-stop source recorded from request")
        harness.wait(lambda: harness.msg("pump_status") is not None and harness.msg("pump_status").on_mask == 0, 4.0, "all pumps OFF after E-stop")
        harness.wait(lambda: harness.msg("wheel_cmd") is not None and harness.msg("wheel_cmd").enable_mask == 0, 4.0, "wheel commands zero after E-stop")
        harness.wait(lambda: esp32.estop_latched and esp32.pumps_on == 0, 4.0, "fake ESP32 latched E-stop with pumps OFF")
        harness.wait(lambda: teensy.estop_latched and not teensy.armed, 4.0, "fake Teensy latched E-stop")
        harness.wait(
            lambda: harness.msg("servo_status") is not None and all(abs(t - 90.0) < 0.01 for t in harness.msg("servo_status").target_deg),
            4.0,
            "servos commanded to safe angles on E-stop",
        )
        check(not harness.msg("safety").motion_allowed, "Safety state forbids motion while latched")

        # Reset without confirm is refused and must not clear the latch.
        req = ResetEmergencyStop.Request()
        req.confirm = False
        req.requested_by = "sim_unconfirmed"
        resp = harness.call(harness.reset_estop_client, req)
        check(resp.success is False and harness.msg("estop").latched, "Unconfirmed reset is refused; E-stop stays latched")
        req.confirm = True
        req.requested_by = "sim_confirmed"
        resp = harness.call(harness.reset_estop_client, req)
        check(resp.success is True, f"Confirmed reset accepted with healthy links: {resp.message}")
        harness.wait(
            lambda: harness.msg("rover_status") is not None
            and harness.msg("rover_status").state == "READY"
            and not harness.msg("estop").latched,
            12.0,
            "rover READY after confirmed E-stop reset",
        )
        harness.wait(lambda: not esp32.estop_latched and esp32.pumps_on == 0 and not esp32.watchdog_latched, 4.0, "ESP32 reset with pumps OFF")
        harness.wait(lambda: not teensy.estop_latched and not teensy.watchdog_latched and teensy.armed, 4.0, "Teensy re-armed after reset")
        check(harness.msg("pump_status").on_mask == 0, "Pumps are not automatically restored after E-stop reset")
        log("STEP 5 PASS: E-stop latches Pi, Teensy and ESP32; pumps off; confirmed reset recovers safely")

        # ---- Science safe-state reset service ----
        harness.send_pump(3, SciencePumpCommand.ACTION_ON)
        harness.wait(lambda: harness.msg("pump_status") is not None and (harness.msg("pump_status").on_mask & 0x04), 5.0, "pump 3 ON before science reset")
        req = ResetScience.Request()
        req.confirm = False
        req.requested_by = "sim_unconfirmed"
        resp = harness.call(harness.reset_science_client, req)
        check(resp.success is False, "Science safe-state reset without confirm is refused")
        req.confirm = True
        req.requested_by = "sim_confirmed"
        resp = harness.call(harness.reset_science_client, req)
        check(resp.success is True, f"Science safe-state reset accepted: {resp.message}")
        harness.wait(lambda: harness.msg("pump_status") is not None and harness.msg("pump_status").on_mask == 0, 5.0, "pumps OFF after science reset")
        harness.wait(
            lambda: harness.msg("servo_status") is not None and all(abs(t - 90.0) < 0.01 for t in harness.msg("servo_status").target_deg),
            5.0,
            "servos at safe target after science reset",
        )
        log("STEP 6 PASS: science safe-state reset (confirm-gated) switches pumps OFF and servos safe")

        # ---- Base heartbeat loss -> independent onboard latch ----
        harness.base_active = False
        harness.wait(lambda: harness.msg("estop") is not None and harness.msg("estop").latched and harness.msg("estop").source == "base_link_loss", 4.0, "base-link-loss E-stop latch")
        harness.wait(lambda: harness.msg("wheel_cmd") is not None and harness.msg("wheel_cmd").enable_mask == 0, 4.0, "zero wheel command after base link loss")
        harness.wait(lambda: teensy.estop_latched, 4.0, "Teensy E-stop asserted after base link loss")
        req = ResetEmergencyStop.Request(confirm=True, requested_by="sim_no_base")
        resp = harness.call(harness.reset_estop_client, req)
        check(resp.success is False, "Reset is refused while base heartbeat is missing")
        harness.base_active = True
        for _ in range(20):
            harness.pump(0.05)
        resp = harness.call(harness.reset_estop_client, req)
        check(resp.success is True, f"Reset accepted after base heartbeat returns: {resp.message}")
        harness.wait(
            lambda: harness.msg("rover_status") is not None and harness.msg("rover_status").state == "READY" and not harness.msg("estop").latched,
            12.0,
            "rover READY after base-link-loss recovery",
        )
        log("STEP 7 PASS: wireless/base loss latches onboard E-stop without base; recovery needs heartbeat + confirmed reset")
        rc = 0
        print(f"\nINTEGRATION SIMULATION PASSED ({len(PASSED)} checks). Logs: {SIM_DIR}")
        return 0
    except Exception as exc:
        print(f"\nINTEGRATION SIMULATION FAILED: {exc}", file=sys.stderr)
        rc = 1
        return rc
    finally:
        harness.base_active = False
        stop_process(base_proc, "base launch")
        stop_process(rover_proc, "rover launch")
        stop_process(discovery, "discovery server")
        teensy.close()
        esp32.close()
        if rc != 0:
            for name in ("rover_launch.log", "base_launch.log", "discovery.log"):
                path = SIM_DIR / name
                if path.is_file():
                    text = path.read_text(errors="replace").replace("\x00", "")
                    print(f"\n--- tail {name} ---\n" + "\n".join(text.splitlines()[-25:]), file=sys.stderr)
        try:
            harness.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
