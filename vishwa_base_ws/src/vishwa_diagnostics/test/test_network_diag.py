import pytest

from vishwa_diagnostics.network_diag import RollingPingStats, parse_ping_output


def test_parse_ping_output():
    out = "64 bytes from 192.168.10.20: icmp_seq=1 ttl=64 time=2.34 ms\n"
    assert parse_ping_output(out, 0) == (True, 2.34)
    assert parse_ping_output(out, 1) == (False, None)
    assert parse_ping_output("Destination Host Unreachable", 1) == (False, None)
    assert parse_ping_output("", 0) == (False, None)


def test_rolling_stats_loss_latency_jitter():
    stats = RollingPingStats(history_size=4)
    empty = stats.summary()
    assert empty.samples == 0 and empty.loss_percent == 100.0
    stats.add(0.0, True, 10.0)
    stats.add(1.0, True, 14.0)
    stats.add(2.0, False, None)
    summary = stats.summary()
    assert summary.samples == 3 and summary.received == 2
    assert summary.loss_percent == pytest.approx(100.0 / 3.0)
    assert summary.last_rtt_ms is None
    assert summary.average_rtt_ms == pytest.approx(12.0)
    assert summary.jitter_ms == pytest.approx(4.0)
    stats.add(3.0, True, 20.0)
    stats.add(4.0, True, 22.0)  # drops the oldest sample (10.0 ms)
    summary = stats.summary()
    assert summary.samples == 4 and summary.received == 3
    assert summary.loss_percent == pytest.approx(25.0)
    assert summary.last_rtt_ms == pytest.approx(22.0)
    assert summary.average_rtt_ms == pytest.approx((14.0 + 20.0 + 22.0) / 3.0)


def test_rolling_stats_validation():
    with pytest.raises(ValueError):
        RollingPingStats(0)
