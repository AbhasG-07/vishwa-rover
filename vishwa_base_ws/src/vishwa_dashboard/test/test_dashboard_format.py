from vishwa_dashboard.dashboard_format import build_dashboard_lines, compact_summary
from vishwa_interfaces.msg import EmergencyStop, RoverStatus, SciencePumpStatus


def sample_rover():
    msg = RoverStatus()
    msg.state = "READY"
    msg.motion_allowed = True
    msg.base_link_ok = True
    msg.teensy_link_ok = True
    msg.esp32_link_ok = True
    msg.motors_enabled = False
    msg.motor_state_name = "ACTIVE"
    msg.wheel_rpm = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    msg.servo_angle_deg = [10.0, 90.0, 170.0]
    msg.battery_valid = True
    msg.battery_voltage = 24.6
    msg.battery_percent = 81.0
    msg.cmd_linear_mps = 0.2
    msg.cmd_angular_radps = -0.1
    msg.pump_on_mask = 0x05
    msg.pump_fault_mask = 0
    return msg


def sample_pump():
    msg = SciencePumpStatus()
    msg.configured_mask = 0x1F
    msg.on_mask = 0x05
    msg.esp32_state = 1
    msg.estop_latched = 0
    msg.watchdog_latched = 0
    return msg


def test_full_dashboard_lines():
    rover = sample_rover()
    estop = EmergencyStop()
    estop.active = False
    estop.latched = False
    pump = sample_pump()
    lines = build_dashboard_lines(rover, 0.1, estop, 0.1, pump, 0.1, diagnostics=["OK    link_rover_pi: rtt=2.0 ms"])
    text = "\n".join(lines)
    assert "state=READY" in text
    assert "E-STOP    CLEAR" in text
    assert "24.62 V" in text or "24.6" in text
    assert "FL ML RL FR MR RR]:     1.0" in text
    assert "10.0    90.0   170.0" in text
    assert "P1 P2 P3 P4 P5]: ON  OFF ON  OFF OFF" in text
    assert "link_rover_pi" in text


def test_stale_rover_and_estop_are_reported_not_faked():
    rover = sample_rover()
    estop = EmergencyStop()
    estop.latched = True
    estop.source = "base_teleop"
    estop.reason = "operator pressed ESC"
    lines = build_dashboard_lines(rover, 10.0, estop, 10.0, sample_pump(), 10.0, stale_timeout_s=1.5)
    text = "\n".join(lines)
    assert "OFFLINE / STALE" in text
    assert "E-STOP    UNKNOWN / STALE" in text
    assert "24.6" not in text  # stale battery is not displayed as current
    assert "feedback stale/unavailable" in text


def test_latched_estop_and_unconfigured_pumps():
    rover = sample_rover()
    estop = EmergencyStop()
    estop.latched = True
    estop.active = True
    estop.source = "safety_manager"
    estop.reason = "watchdog"
    pump = sample_pump()
    pump.configured_mask = 0x07  # pumps 4 and 5 not configured
    pump.on_mask = 0x01
    text = "\n".join(build_dashboard_lines(rover, 0.0, estop, 0.0, pump, 0.0))
    assert "E-STOP    LATCHED" in text
    assert "source=safety_manager" in text
    assert "P1 P2 P3 P4 P5]: ON  OFF OFF N/C N/C" in text
    assert compact_summary(rover, 0.0, estop, 0.0) == "state=READY estop=LATCHED"


def test_compact_summary_unknown():
    assert compact_summary(None, None, None, None) == "state=OFFLINE estop=UNKNOWN"
