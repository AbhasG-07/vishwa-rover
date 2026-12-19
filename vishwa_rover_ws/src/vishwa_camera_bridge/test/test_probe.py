import socket

from vishwa_camera_bridge.probe import tcp_probe


def test_tcp_probe_closed_port_is_unreachable():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    reachable, latency_ms = tcp_probe("127.0.0.1", port, 0.2)
    assert reachable is False and latency_ms >= 0.0


def test_tcp_probe_accepting_port_is_reachable():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    port = server.getsockname()[1]
    try:
        reachable, latency_ms = tcp_probe("127.0.0.1", port, 1.0)
        # Accept in a background-safe way: the kernel completes the handshake
        # even before userspace accept() for a backlog-1 listening socket.
        assert reachable is True and latency_ms >= 0.0
    finally:
        server.close()
