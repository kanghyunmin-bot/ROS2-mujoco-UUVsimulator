"""Managed BlueROV2 vehicle link. No SITL, GUI or flight hardware required."""
import json
import socket
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from uuv_mujoco import zenoh_vehicle as zv
from uuv_mujoco.sitl import _session_options


@pytest.mark.parametrize("args,ros", [
    (["--zenoh-manual"], False),
    (["--zenoh"], True),
    (["--zenoh", "--zenoh-port=65536"], False),
    (["--sitl-instance=-1"], False),
])
def test_invalid_sessions(args, ros):
    with pytest.raises(ValueError):
        _session_options(args, ros)


def test_forward_only_simulator_options():
    options, rest = _session_options(["--zenoh", "--zenoh-manual", "--zenoh-port=7548",
                                      "--headless", "--sitl-instance", "73"], False)
    assert rest == ["--headless", "--zenoh", "--zenoh-port", "7548"]
    assert options.sitl_instance == 73 and options.zenoh_manual
    default, rest = _session_options([], False)
    assert not rest and not default.zenoh_manual and default.sitl_instance == 72


def _client():
    sub = Mock()
    sub.system.get_system_id.return_value = 1
    sub.system.is_connected.return_value = True
    sub.read.return_value = {"base_mode": 128, "custom_mode": 2}
    return sub


def _packet(**fields):
    record = dict(seq=1, monotonic_s=10., x=.3, y=-.2, z=.6, r=.1)
    record.update(fields)
    return json.dumps(record).encode()


def _sample(raw):
    return SimpleNamespace(payload=SimpleNamespace(to_bytes=lambda: raw))


def test_optional_roll_is_validated_and_returns_to_neutral(monkeypatch):
    vehicle = zv._Vehicle(_client(), True)
    monkeypatch.setattr(zv.time, "monotonic", lambda: 10.)
    for value in (True, 1.2, -1.5, float("nan")):
        vehicle.receive(_sample(_packet(roll=value)))
    vehicle.tick()
    assert vehicle.rejected == 4
    vehicle.sub.manual_with_roll.assert_not_called()
    vehicle.receive(_sample(_packet(roll=-.2)))
    vehicle.tick()
    vehicle.sub.manual_with_roll.assert_called_once_with(.3, -.2, .6, .1, -.2)
    monkeypatch.setattr(zv.time, "monotonic", lambda: 10.26)
    vehicle.tick()
    vehicle.sub.manual.assert_called_once_with(*zv.NEUTRAL)


def test_vehicle_status_missing_link_is_unknown():
    sub = _client()
    vehicle = zv._Vehicle(sub, False)
    live = json.loads(vehicle.status(vehicle.tick()))
    assert live["armed"] and live["custom_mode"] == 2 and live["connected"]
    assert live["system_id"] == 1 and not live["manual_enabled"]
    sub.read.side_effect = TimeoutError
    lost = json.loads(vehicle.status(vehicle.tick()))
    assert not lost["connected"] and lost["custom_mode"] is None and lost["armed"] is None
    vehicle.receive(_sample(_packet(monotonic_s=time.monotonic())))
    vehicle.tick()
    sub.manual.assert_not_called()


def test_reject_malformed_stale_wrong_range_and_replays(monkeypatch):
    vehicle = zv._Vehicle(_client(), True)
    monkeypatch.setattr(zv.time, "monotonic", lambda: 10.)
    bad = [b"!ERR!", b"{}", b"[0]", b"x"*513, _packet(seq=True), _packet(seq=-1),
           _packet(x=float("nan")), _packet(z=-.1), _packet(y=2), _packet(r="0"),
           _packet(monotonic_s=9.75), _packet(monotonic_s=10.1), _packet(arm=True)]
    for raw in bad:
        vehicle.receive(_sample(raw))
    vehicle.tick()
    vehicle.sub.manual.assert_not_called()
    vehicle.receive(_sample(_packet(seq=2)))
    vehicle.receive(_sample(_packet(seq=2, x=.9)))
    vehicle.receive(_sample(_packet(seq=1)))
    vehicle.tick()
    assert vehicle.rejected == len(bad) + 2
    vehicle.sub.manual.assert_called_once_with(.3, -.2, .6, .1)


@pytest.mark.parametrize("disconnect", [True, False])
def test_neutral_on_timeout_or_disconnect(monkeypatch, disconnect):
    sub = _client()
    vehicle = zv._Vehicle(sub, True)
    monkeypatch.setattr(zv.time, "monotonic", lambda: 10.)
    vehicle.receive(_sample(_packet()))
    vehicle.tick()
    sub.manual.assert_called_once_with(.3, -.2, .6, .1)
    vehicle.receive(_sample(_packet(seq=2)))
    if disconnect:
        sub.system.is_connected.return_value = False
    else:
        monkeypatch.setattr(zv.time, "monotonic", lambda: 10.25)
    vehicle.tick()
    vehicle.tick()
    assert vehicle.rejected == 1 and vehicle.until is None
    assert sub.manual.call_count == 2
    sub.manual.assert_called_with(*zv.NEUTRAL)


def test_failed_mavsdk_send_does_not_report_active(monkeypatch):
    sub = _client()
    sub.manual.side_effect = TimeoutError
    vehicle = zv._Vehicle(sub, True)
    monkeypatch.setattr(zv.time, "monotonic", lambda: 10.)
    vehicle.receive(_sample(_packet()))
    with pytest.raises(TimeoutError):
        vehicle.tick()
    assert not json.loads(vehicle.status(None))["manual_active"]


def test_local_zenoh_status_and_neutral_on_close():
    zenoh = pytest.importorskip("zenoh")
    pytest.importorskip("mavsdk")
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    cfg = zenoh.Config()
    cfg.insert_json5("listen/endpoints", json.dumps([f"tcp/127.0.0.1:{port}"]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    sub = _client()
    rows = []
    with zenoh.open(cfg) as session:
        with session.declare_subscriber(zv.VEHICLE, lambda s: rows.append(json.loads(s.payload.to_bytes()))):
            with zv.vehicle_link(sub, port, manual=True):
                deadline = time.monotonic() + 3.
                while time.monotonic() < deadline and not sub.manual.called:
                    if rows:
                        session.put(zv.MANUAL, _packet(monotonic_s=time.monotonic()))
                    time.sleep(.02)
                assert rows and rows[0]["connected"] and rows[0]["manual_enabled"]
                sub.manual.assert_called_once_with(.3, -.2, .6, .1)
            sub.manual.assert_called_with(*zv.NEUTRAL)
