from vishwa_diagnostics.system_stats import (
    cpu_percent_from_samples,
    read_cpu_times,
    read_disk_percent,
    read_memory_percent,
    read_network_counters,
    read_temperature_c,
)


def test_cpu_times_and_percent(tmp_path):
    stat = tmp_path / "stat"
    stat.write_text("cpu  100 0 100 800 0 0 0 0 0 0\ncpu0 1 2 3 4\n")
    first = read_cpu_times(str(stat))
    assert first == (800, 1000)
    # Next sample: 50 more user, 50 more system, 100 more idle => 50% busy.
    stat.write_text("cpu  150 0 150 900 0 0 0 0 0 0\n")
    second = read_cpu_times(str(stat))
    assert cpu_percent_from_samples(first, second) == 50.0
    assert cpu_percent_from_samples(first, first) is None
    assert cpu_percent_from_samples(None, second) is None
    assert read_cpu_times(str(tmp_path / "missing")) is None


def test_memory_percent(tmp_path):
    meminfo = tmp_path / "meminfo"
    meminfo.write_text("MemTotal:       1000 kB\nMemFree:         100 kB\nMemAvailable:    250 kB\n")
    assert read_memory_percent(str(meminfo)) == 75.0
    meminfo.write_text("MemTotal:       1000 kB\nMemFree:         400 kB\nBuffers:         100 kB\nCached:          100 kB\n")
    assert read_memory_percent(str(meminfo)) == 40.0
    assert read_memory_percent(str(tmp_path / "missing")) is None


def test_temperature(tmp_path):
    zone = tmp_path / "thermal_zone0"
    zone.mkdir()
    (zone / "temp").write_text("55000\n")
    assert read_temperature_c(str(tmp_path / "thermal_zone*" / "temp")) == 55.0
    (zone / "temp").write_text("47\n")
    assert read_temperature_c(str(tmp_path / "thermal_zone*" / "temp")) == 47.0
    assert read_temperature_c(str(tmp_path / "none*" / "temp")) is None


def test_disk_percent():
    value = read_disk_percent("/")
    assert value is not None and 0.0 <= value <= 100.0
    assert read_disk_percent("/definitely/not/a/real/path") is None


def test_network_counters(tmp_path):
    stats = tmp_path / "eth9" / "statistics"
    stats.mkdir(parents=True)
    for key, value in {
        "rx_bytes": 1000,
        "tx_bytes": 2000,
        "rx_errors": 0,
        "tx_errors": 1,
        "rx_dropped": 2,
        "tx_dropped": 0,
    }.items():
        (stats / key).write_text(f"{value}\n")
    counters = read_network_counters("eth9", str(tmp_path))
    assert counters == {
        "rx_bytes": 1000,
        "tx_bytes": 2000,
        "rx_errors": 0,
        "tx_errors": 1,
        "rx_dropped": 2,
        "tx_dropped": 0,
    }
    assert read_network_counters("missing", str(tmp_path)) is None
