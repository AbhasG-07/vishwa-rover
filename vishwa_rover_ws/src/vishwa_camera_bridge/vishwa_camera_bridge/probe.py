"""TCP reachability probe for RTSP camera ports (non-blocking worker use)."""

from __future__ import annotations

import socket
import time
from typing import Tuple


def tcp_probe(host: str, port: int, timeout_s: float) -> Tuple[bool, float]:
    """Attempt a TCP connection. Returns (reachable, latency_ms)."""
    start = time.monotonic()
    try:
        with socket.create_connection((host, int(port)), timeout=float(timeout_s)):
            return True, (time.monotonic() - start) * 1000.0
    except OSError:
        return False, (time.monotonic() - start) * 1000.0
