import math
import struct

import pytest

from vishwa_esp32_bridge import codec as c


def test_servo_command_roundtrip_and_validation():
    cmd = c.ServoCommandData(servo_id=0, command=c.SERVO_CMD_PRESET_2, angle_cdeg=0)
    payload = c.encode_servo_command(cmd)
    assert payload == bytes([0, 2, 0, 0])
    assert c.decode_servo_command(payload) == cmd
    direct = c.ServoCommandData(servo_id=3, command=c.SERVO_CMD_DIRECT_ANGLE, angle_cdeg=12345)
    assert c.decode_servo_command(c.encode_servo_command(direct)) == direct
    with pytest.raises(c.PayloadError):
        c.encode_servo_command(c.ServoCommandData(4, 0, 9000))
    with pytest.raises(c.PayloadError):
        c.encode_servo_command(c.ServoCommandData(1, 7, 0))
    with pytest.raises(c.PayloadError):
        c.encode_servo_command(c.ServoCommandData(1, 0, 18001))
    with pytest.raises(c.PayloadError):
        c.decode_servo_command(b"\x01\x00" + struct.pack("<h", 18001))


def test_servo_status_layout():
    st = c.ServoStatusData(
        timestamp_ms=0x01020304,
        position_deg=[10.5, 20.25, 30.0],
        target_deg=[90.0, 100.5, 170.0],
        state=[1, 2, 4],
        attached_mask=0x03,
        fault_mask=0x04,
    )
    payload = c.encode_servo_status(st)
    assert len(payload) == 33
    assert payload[0:4] == bytes([4, 3, 2, 1])
    assert payload[28:33] == bytes([1, 2, 4, 0x03, 0x04])
    decoded = c.decode_servo_status(payload)
    assert decoded.timestamp_ms == st.timestamp_ms
    assert decoded.state == st.state
    assert decoded.attached_mask == 3 and decoded.fault_mask == 4
    for a, b in zip(decoded.position_deg + decoded.target_deg, st.position_deg + st.target_deg):
        assert math.isclose(a, b, rel_tol=1e-6)
    with pytest.raises(c.PayloadError):
        c.decode_servo_status(payload[:-1])


def test_pump_command_roundtrip_and_validation():
    for cmd in (
        c.PumpCommandData(1, c.PUMP_ACTION_ON),
        c.PumpCommandData(5, c.PUMP_ACTION_OFF),
        c.PumpCommandData(0, c.PUMP_ACTION_ALL_OFF),
    ):
        payload = c.encode_pump_command(cmd)
        assert len(payload) == 2
        assert c.decode_pump_command(payload) == cmd
    for bad in (
        c.PumpCommandData(0, c.PUMP_ACTION_ON),
        c.PumpCommandData(6, c.PUMP_ACTION_OFF),
        c.PumpCommandData(1, 3),
    ):
        with pytest.raises(c.PayloadError):
            c.encode_pump_command(bad)
    with pytest.raises(c.PayloadError):
        c.decode_pump_command(bytes([0, 1]))


def test_pump_status_roundtrip():
    st = c.PumpStatusData(
        timestamp_ms=0xA0B0C0D0,
        on_mask=0x05,
        relay_mask=0x05,
        fault_mask=0x0A,
        configured_mask=0x1F,
        state=c.STATE_ESTOP_LATCHED,
        estop_latched=True,
        watchdog_latched=False,
    )
    payload = c.encode_pump_status(st)
    assert len(payload) == 11
    assert payload[0:4] == bytes([0xD0, 0xC0, 0xB0, 0xA0])
    assert payload[4:11] == bytes([0x05, 0x05, 0x0A, 0x1F, 2, 1, 0])
    assert c.decode_pump_status(payload) == st


def test_auxiliary_payloads():
    assert c.decode_emergency_stop(c.encode_emergency_stop(True)) is True
    with pytest.raises(c.PayloadError):
        c.decode_emergency_stop(b"\x02")
    assert c.decode_reset_fault(c.encode_reset_fault(True, False)) == (True, False)
    hb = c.decode_heartbeat(c.encode_heartbeat(123456, 1))
    assert hb == c.HeartbeatData(uptime_ms=123456, state=1)
    assert c.STATE_NAMES[2] == "ESTOP_LATCHED"
