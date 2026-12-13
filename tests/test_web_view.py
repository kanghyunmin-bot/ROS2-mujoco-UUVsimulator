"""Viewer tests run without an X11 display, a live robot or the Zenoh runtime."""
import base64
from contextlib import closing
import http.client
import json
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
from unittest.mock import patch

from tools.zenoh_view import Handler, KEY, LOOPBACK, Monitor


def snapshot(monitor, t):
    with patch("tools.zenoh_view.time.monotonic", return_value=t):
        return monitor.snapshot()


def test_sensor_gap_staleness_and_restart():
    monitor = Monitor()
    for n, t in [(1, 90.), (2, 99.), (4, 100.)]:
        monitor.ingest("bar30", dict(seq=n, capture_s=t, pressure_pa=107000, truth=123), t)
    row = snapshot(monitor, 100.1)["streams"]["bar30"]
    assert row["gaps"] == 1 and row["hz"] == 1.0 and row["live"]
    assert "truth" not in row
    stale = snapshot(monitor, 101.)["streams"]["bar30"]
    assert not stale["live"] and stale["hz"] == 0
    monitor.ingest("bar30", dict(seq=0, capture_s=0., pressure_pa=106000), 102.)
    restarted = snapshot(monitor, 102.)["streams"]["bar30"]
    assert restarted["gaps"] == 0 and restarted["hz"] == .5


def test_sweep_does_not_retain_previous_run_or_expired_returns():
    monitor = Monitor()
    for n, angle in [(21, 0), (1, 399)]:
        monitor.ingest("ping360", dict(seq=n, capture_s=n, angle_grad=angle,
                                       profile=[0, 91, 3] * 144), 30.)
    sweep = base64.b64decode(snapshot(monitor, 31.)["sonar"])
    assert len(sweep) == 400 * 144
    assert max(sweep[:-144]) == 0 and max(sweep[-144:]) == 91
    assert max(base64.b64decode(snapshot(monitor, 40.)["sonar"])) == 0


def test_bad_packets_do_not_replace_valid_readings():
    monitor = Monitor()
    monitor.ingest("bar30", dict(seq=0, capture_s=0., pressure_pa=102000), 10.)
    for k, data in [("imu", b"!"), ("bar30", b'{"seq":1,"capture_s":0,"pressure_pa":NaN}'),
                    ("ping360", b'{"seq":0,"capture_s":0,"angle_grad":400,"profile":[1]}'),
                    ("other", b"!")]:
        monitor.receive(SimpleNamespace(key_expr=KEY+k, payload=SimpleNamespace(to_bytes=lambda: data)))
    report = snapshot(monitor, 10.2)
    assert report["malformed"] == 3
    assert report["streams"]["bar30"]["pressure_pa"] == 102000


def test_viewer_is_read_only_and_requires_loopback_host():
    with ThreadingHTTPServer((LOOPBACK, 0), Handler) as server:
        server.monitor = Monitor()
        task = threading.Thread(target=server.serve_forever, daemon=True)
        task.start()
        try:
            def call(method, path, headers=None):
                with closing(http.client.HTTPConnection(LOOPBACK, server.server_port, timeout=3)) as conn:
                    conn.request(method, path, headers=headers or {})
                    response = conn.getresponse()
                    return response.status, response.read()

            assert call("GET", "/health") == (200, b"uuv-sim-zenoh")
            assert call("GET", "/health", {"Host": "invalid.example"})[0] == 403
            assert call("GET", "/frame.jpg")[0] == 503
            assert call("GET", "/../README.md")[0] == 404
            assert call("POST", "/api/sensors")[0] == 501
            assert json.loads(call("GET", "/api/sensors")[1])["streams"] == {}
        finally:
            server.shutdown()
            task.join(timeout=2)
