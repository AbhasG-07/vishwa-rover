import struct

import pytest

from vishwa_common.protocol import FrameParser, encode_frame
from vishwa_teensy_bridge import codec as c


def test_command_roundtrip_and_exact_size():
    cmd = c.MotorCommandData(
        enable_mask=0x3F,
        target_rpm=[100, -100, 200, -200, 0, 32767],
        duty_permille=[1000, -1000, 0, 250, -250, 1],
    )
    payload = c.encode_motor_command(cmd)
    assert len(payload) == 25
    assert payload[0] == 0x3F
    assert payload[1:3] == struct.pack("<h", 100)
    decoded = c.decode_motor_command(payload)
    assert decoded == cmd


def test_command_validation():
    with pytest.raises(c.PayloadError):
        c.encode_motor_command(c.MotorCommandData(enable_mask=0x40))
    with pytest.raises(c.PayloadError):
        c.encode_motor_command(c.MotorCommandData(duty_permille=[1001, 0, 0, 0, 0, 0]))
    with pytest.raises(c.PayloadError):
        c.encode_motor_command(c.MotorCommandData(target_rpm=[0, 0, 0]))
    with pytest.raises(c.PayloadError):
        c.decode_motor_command(b"\x00" * 24)
    bad = bytearray(c.encode_motor_command(c.MotorCommandData()))
    bad[13:15] = struct.pack("<h", 1001)
    with pytest.raises(c.PayloadError):
        c.decode_motor_command(bytes(bad))


def test_feedback_roundtrip_layout():
    fb = c.MotorFeedbackData(
        timestamp_ms=0xDEADBEEF,
        measured_rpm=[1, -2, 3, -4, 5, -6],
        encoder_counts=[-2147483648, -1, 0, 1, 7, 2147483647],
        applied_duty_permille=[100, -100, 200, -200, 300, -300],
        encoder_valid_mask=0x15,
        enabled_mask=0x2A,
    )
    payload = c.encode_motor_feedback(fb)
    assert len(payload) == 54
    assert payload[:4] == struct.pack("<I", 0xDEADBEEF)
    assert payload[16:20] == struct.pack("<i", -2147483648)
    assert payload[52] == 0x15 and payload[53] == 0x2A
    assert c.decode_motor_feedback(payload) == fb


def test_status_roundtrip_layout():
    st = c.MotorStatusData(
        uptime_ms=0x01020304,
        state=c.STATE_ACTIVE,
        enabled_mask=0x3F,
        fault_mask=0x04,
        configured_mask=0x3F,
        command_age_ms=12,
        watchdog_timeout_ms=250,
        command_timeout_ms=150,
        consecutive_errors=3,
        last_good_seq=65530,
        watchdog_remaining_ms=238,
    )
    payload = c.encode_motor_status(st)
    assert len(payload) == 20
    assert payload[0:4] == bytes([4, 3, 2, 1])
    assert payload[4:8] == bytes([1, 0x3F, 0x04, 0x3F])
    assert c.decode_motor_status(payload) == st
    with pytest.raises(c.PayloadError):
        c.decode_motor_status(payload[:-1])


def test_auxiliary_payloads():
    assert c.encode_emergency_stop(True) == b"\x01"
    assert c.decode_emergency_stop(b"\x01") is True
    with pytest.raises(c.PayloadError):
        c.decode_emergency_stop(b"\x02")
    assert c.encode_reset_fault(True, True) == b"\x01\x01"
    assert c.decode_reset_fault(b"\x01\x01") == (True, True)
    hb = c.encode_heartbeat(0x12345678, 1)
    assert len(hb) == 8 and hb[0:4] == struct.pack("<I", 0x12345678)
    assert c.decode_heartbeat(hb) == c.HeartbeatData(uptime_ms=0x12345678, state=1)
    cfg = c.encode_configuration(c.CONFIG_OPCODE_SET_WATCHDOG_MS, 300)
    assert len(cfg) == 3 and c.decode_configuration(cfg) == c.ConfigurationData(2, 300)
    with pytest.raises(c.PayloadError):
        c.encode_configuration(2, 70000)


def test_frames_share_vishwa_framing_and_parser():
    cmd = c.MotorCommandData(enable_mask=0x01, target_rpm=[10, 0, 0, 0, 0, 0], duty_permille=[50, 0, 0, 0, 0, 0])
    frame = encode_frame(c.MSG_MOTOR_COMMAND, 0x1234, c.encode_motor_command(cmd))
    assert frame[:8] == b"\xaa\x55\x01\x01\x34\x12\x19\x00"
    parser = FrameParser()
    frames = parser.feed(frame)
    assert len(frames) == 1 and frames[0].msg_type == c.MSG_MOTOR_COMMAND
    assert c.decode_motor_command(frames[0].payload) == cmd
    assert c.STATE_FAULT_STATES == {2, 3, 4}
