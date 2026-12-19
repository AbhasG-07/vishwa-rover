from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

from vishwa_common.qos import profile_names, qos_file_path, qos_profile, qos_spec


def test_required_profiles_exist():
    names = profile_names()
    for required in (
        "state_latched",
        "command_latest",
        "command_burst",
        "telemetry",
        "diagnostics",
        "heartbeat",
        "sensor_data",
    ):
        assert required in names
    assert qos_file_path().is_file()


def test_state_latched_profile_is_transient_local_reliable():
    qos = qos_profile("state_latched")
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert qos.history == HistoryPolicy.KEEP_LAST
    assert qos.depth == 1


def test_command_and_sensor_profiles():
    cmd = qos_spec("command_latest")
    assert cmd == {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 1,
    }
    sensor = qos_profile("sensor_data")
    assert sensor.reliability == ReliabilityPolicy.BEST_EFFORT
    assert sensor.durability == DurabilityPolicy.VOLATILE
    assert qos_profile("diagnostics").depth == 10
    assert qos_profile("sensor_data", depth=2).depth == 2


def test_unknown_profile_raises():
    try:
        qos_profile("does_not_exist")
    except KeyError as exc:
        assert "does_not_exist" in str(exc)
    else:
        raise AssertionError("expected KeyError")
