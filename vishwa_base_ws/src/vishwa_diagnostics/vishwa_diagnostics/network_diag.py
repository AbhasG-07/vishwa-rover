"""Pure helpers for base-station link diagnostics (ping parsing and rolling loss/latency)."""

from __future__ import annotations

import math
import re
import subprocess
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

_TIME_RE = re.compile(r"time=([0-9.]+)\s*ms")


def parse_ping_output(output: str, returncode: int) -> Tuple[bool, Optional[float]]:
    match = _TIME_RE.search(output or "")
    rtt = float(match.group(1)) if match else None
    if returncode == 0 and rtt is not None:
        return True, rtt
    return False, None


def ping_once(host: str, timeout_s: float = 1.0) -> Tuple[bool, Optional[float]]:
    """Run one ICMP echo via the system ping binary without blocking callers that use threads."""
    wait_s = max(1, int(math.ceil(timeout_s)))
    try:
        completed = subprocess.run(
            ["ping", "-n", "-c", "1", "-W", str(wait_s), host],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=wait_s + 1.5,
            check=False,
            env={"LC_ALL": "C", "PATH": "/usr/sbin:/usr/bin:/sbin:/bin"},
        )
    except (OSError, subprocess.TimeoutExpired):
        return False, None
    return parse_ping_output(completed.stdout, completed.returncode)


@dataclass(frozen=True)
class PingSummary:
    samples: int
    received: int
    loss_percent: float
    last_rtt_ms: Optional[float]
    average_rtt_ms: Optional[float]
    jitter_ms: Optional[float]


class RollingPingStats:
    def __init__(self, history_size: int = 10) -> None:
        if history_size <= 0:
            raise ValueError("history_size must be > 0")
        self.history_size = int(history_size)
        self._samples: Deque[Tuple[float, bool, Optional[float]]] = deque(maxlen=self.history_size)

    def add(self, timestamp: float, reachable: bool, rtt_ms: Optional[float]) -> None:
        self._samples.append((float(timestamp), bool(reachable), None if rtt_ms is None else float(rtt_ms)))

    def summary(self) -> PingSummary:
        samples = len(self._samples)
        if samples == 0:
            return PingSummary(0, 0, 100.0, None, None, None)
        received = sum(1 for _t, ok, _r in self._samples if ok)
        rtts = [r for _t, ok, r in self._samples if ok and r is not None]
        loss = 100.0 * (samples - received) / samples
        last_rtt = self._samples[-1][2] if self._samples[-1][1] else None
        avg = sum(rtts) / len(rtts) if rtts else None
        if len(rtts) >= 2:
            jitter = sum(abs(rtts[i] - rtts[i - 1]) for i in range(1, len(rtts))) / (len(rtts) - 1)
        else:
            jitter = 0.0 if rtts else None
        return PingSummary(samples, received, loss, last_rtt, avg, jitter)
