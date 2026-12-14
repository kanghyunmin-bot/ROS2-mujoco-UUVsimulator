"""Native FCU delivery stays immediate even when observer work spans ticks."""
from types import SimpleNamespace

import numpy as np
import pytest


def _run(simulator, staged):
    from bridge.sensor_runtime import SensorRuntime
    from bridge.zenoh_sensors import SensorPublisher
    from bridge.ping360_inbox import PingConfigInbox

    sim = simulator("--engine", "mujoco")
    owner = SensorRuntime(sim.model, lambda *_: None, sensor_hz=100.)
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._epoch, wire._battery_due_ns, wire._pending_ping = -1, 0, None
    wire._stage_native, wire._pending_snapshot = staged, None
    wire.count = {}
    wire._inbox = PingConfigInbox()
    sent, frames = [], []
    wire._send = lambda key, value: sent.append((key, value))
    wire.session = SimpleNamespace(close=lambda: None)
    owner.native_sensors = wire
    owner.enable_sitl = True
    build = owner._build_and_send_sitl_sensor_snapshot

    def capture(data):
        frames.append(data.time)
        return build(data)

    owner._build_and_send_sitl_sensor_snapshot = capture
    try:
        d = sim.data
        for i in [*range(352), 400, 0, 5, 10, 15, 20]:
            d.time = i * .0005
            d.qpos[0] = .02 * np.sin(i)
            d.qvel[:6] = np.array([.3, -.2, -.1, .02, .01, .03]) * np.cos(i)
            owner.publish(d)
            if i == 0 and len(frames) == 1:
                assert bool(wire._pending_snapshot) == staged
                assert (len(sent) == 0) == staged
            if i == 1:
                assert wire._pending_snapshot is None and sent
                assert frames == [0.]
                assert bool(wire._pending_ping) == staged
    finally:
        owner.shutdown()
    assert wire._pending_snapshot is None and wire._pending_ping is None
    assert {k for k, _ in sent} >= {"imu", "bar30", "dvl", "ping360", "battery", "clock"}
    return frames, sent


def test_same_packet_payloads_at_original_capture_times_including_reset_and_close(simulator):
    immediate = _run(simulator, False)
    staged = _run(simulator, True)
    assert staged == immediate


def test_overwrite_is_rejected():
    from bridge.zenoh_sensors import SensorPublisher
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._pending_snapshot = object()
    with pytest.raises(RuntimeError, match="pending"):
        wire._stage_snapshot(None, None, None, None, None, None)
