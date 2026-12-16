"""Ping360 owns one private scene. Tests deliberately control its consumer."""
import json
import threading
import time
from types import SimpleNamespace

import pytest

from bridge.ping360_worker import PingWorker, worker_requested
from bridge.ping360_inbox import PingConfigInbox
from bridge.sensor_runtime import SensorRuntime
from bridge.zenoh_sensors import SensorPublisher


def wait_idle(worker):
    # Only tests run the producer faster than the real-time plant.
    deadline = time.monotonic() + 3
    while worker.completed != worker.submitted:
        worker.check()
        assert time.monotonic() < deadline
        time.sleep(.001)


def replay(sim, threaded):
    owner = SensorRuntime(sim.model, lambda *_: None, sensor_hz=100.)
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._epoch, wire._battery_due_ns, wire._pending_ping = -1, 0, None
    wire._inbox = PingConfigInbox()
    events = []
    streams = ("clock", "battery", "ack/ping360", "ping360", "imu", "bar30", "dvl")
    wire.count = dict.fromkeys(streams, 0)
    wire.pub = {k: SimpleNamespace(put=lambda raw, attachment, k=k: events.append((k, raw)))
                for k in streams}
    wire.session = SimpleNamespace(close=lambda: events.append(("closed", b"")))
    owner.native_sensors = wire
    owner.enable_sitl = True
    from sim.scheduling import Calendar
    owner.schedule = Calendar()
    if threaded:
        wire._start_ping_worker(owner)
    data = sim.data
    ticks = [*range(321), 320, *range(101)]
    try:
        for n, tick in enumerate(ticks):
            if n in (60, 140, 160):
                wire._inbox._pending.append(json.dumps(dict(seq=min(n, 140), gain_setting=2)).encode())
            owner._surface_height_sampler = lambda pos, t: -100. if .09 <= t < .13 else 100.
            data.time = tick * .0005
            data.qpos[0] = tick * .0002
            owner.publish(data)
            if threaded and n + 1 < len(ticks):
                wait_idle(wire._ping_worker)
            if not threaded and wire._pending_ping is not None:
                wire._flush_ping()
    finally:
        owner.shutdown()
    assert events[-1][0] == "closed"
    return [(k, raw) for k, raw in events if k in ("ping360", "ack/ping360", "clock")]


def test_worker_matches_wire_bytes_over_settings_dry_pause_and_rewind(simulator):
    sim = simulator("--engine", "mujoco")
    expected = replay(sim, False)
    assert replay(sim, True) == expected
    sonar = [json.loads(raw) for k, raw in expected if k == "ping360"]
    assert len(sonar) > 5 and [p["seq"] for p in sonar] == list(range(len(sonar)))
    assert [json.loads(raw)["ok"] for k, raw in expected if k == "ack/ping360"] == [True, True, False]


def test_full_worker_and_epoch_change_fail_without_overwriting(simulator, monkeypatch):
    from bridge.ping360_sim import Ping360Simulator
    update = Ping360Simulator.update
    observed = []

    def record(sonar, data, stamp):
        observed.append((data.time, data.qpos[0], sonar.config.gain_setting))
        return update(sonar, data, stamp)

    monkeypatch.setattr(Ping360Simulator, "update", record)
    sim = simulator("--engine", "mujoco")
    owner = SensorRuntime(sim.model, lambda *_: None)
    entered, resume = threading.Event(), threading.Event()
    sent = []

    def stall(sample):
        entered.set()
        assert resume.wait(3)
        sent.append(sample.sim_time_s)

    gain = owner._ping360_config.gain_setting
    w = PingWorker(sim.model, stall)
    try:
        w.boundary(0, owner._ping360_config)
        sim.data.time = 0.
        sim.data.qpos[0] = .1
        w.submit(sim.data, True)
        assert entered.wait(3)
        sim.data.time = .02
        sim.data.qpos[0] = .2
        w.submit(sim.data, True)
        sim.data.time = 10.
        sim.data.qpos[0] = 99.
        owner._ping360_config.gain_setting = (gain + 1) % 3
        with pytest.raises(RuntimeError, match="full"):
            w.submit(sim.data, True)
        with pytest.raises(RuntimeError, match="pending"):
            w.boundary(1, owner._ping360_config)
        with pytest.raises(RuntimeError, match="pending"):
            w.boundary(0, type(owner._ping360_config)())
    finally:
        resume.set()
        w.close()
        owner.shutdown()
    assert w.completed == w.submitted == 2 and not w.thread.is_alive()
    assert observed == [(0., .1, gain), (.02, .2, gain)]
    assert len(sent) == 2 and 0 < sent[1] <= .02


def test_failed_worker_propagates_and_closes_session(simulator):
    sim = simulator("--engine", "mujoco")
    owner = SensorRuntime(sim.model, lambda *_: None)
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._pending_ping = None
    closed = threading.Event()
    wire.session = SimpleNamespace(close=closed.set)
    wire._send = lambda *args: 1 / 0
    wire._start_ping_worker(owner)
    worker = wire._ping_worker
    with pytest.raises(ValueError, match="single"):
        wire._start_ping_worker(owner)
    worker.boundary(0, owner._ping360_config)
    worker.submit(sim.data, True)
    with pytest.raises(RuntimeError, match="failed") as error:
        wire.close()
    assert isinstance(error.value.__cause__, ZeroDivisionError)
    assert closed.is_set() and not worker.thread.is_alive()
    owner.shutdown()


def test_opt_in_only():
    assert not worker_requested("0", "legacy", "cuda")
    assert worker_requested("1", "static", "cpu")
    for args in (("x", "static", "cpu"), ("1", "static", "cuda"),
                 ("1", "legacy", "cpu"), ("1", "split", "cpu"), ("1", "shadow", "cpu")):
        with pytest.raises(ValueError, match="UUV_PING_WORKER"):
            worker_requested(*args)
