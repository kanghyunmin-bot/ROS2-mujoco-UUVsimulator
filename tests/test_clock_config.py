"""Check the shared clock and the bounded Ping360 config path without ROS."""

from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import pytest

from bridge.ping360_inbox import PingConfigInbox
from bridge.ros2_bridge_publish_ros import publish_ros_state
from bridge.simulation_clock import SimulationClock, to_nanoseconds
from bridge.sensor_runtime import SensorRuntime
from bridge.zenoh_sensors import SensorPublisher


def test_clock_pause_rewind_and_legacy_ros_output():
    clock = SimulationClock()
    assert clock.packet() == {"sim_ns": 0, "epoch": 0}
    clock.update(1.9999999996)
    clock.update(1.9999999996)
    assert clock.packet() == {"sim_ns": 2_000_000_000, "epoch": 0}
    clock.update(.012345678)
    assert clock.packet() == {"sim_ns": 12345678, "epoch": 1}

    # Exercise the optional adapter all the way through its publish scheduler.
    messages = []
    def publish(pub, msg, key):
        messages.append((key, msg.clock.sec, msg.clock.nanosec))
        return True

    owner = SimpleNamespace(
        Clock=lambda: SimpleNamespace(clock=SimpleNamespace()),
        pub_clock=object(), pub_uuv_mujoco_clock=object(),
        _safe_publish=publish, _ros_ok=True, _ros_error_reported=False,
        _publish_static_context=lambda stamp, seconds: seconds == .012345678,
        _flush_ros_publish_jobs=lambda *args: messages.append(("jobs",)),
    )
    publish_ros_state(owner, object(), SimpleNamespace(sim_t=.012345678), clock, general_due=True)
    assert messages == [("/clock", 0, 12345678), ("/uuv_mujoco/clock", 0, 12345678), ("jobs",)]


@pytest.mark.parametrize("bad", [-1., float("inf"), float("nan")])
def test_invalid_clock_is_not_published(bad):
    with pytest.raises(ValueError):
        to_nanoseconds(bad)


def packet(raw):
    class Payload(bytes):
        def to_bytes(self):
            return bytes(self)
    return SimpleNamespace(payload=Payload(raw))


def test_config_does_not_change_an_inactive_sonar_or_accept_malformed_packets():
    inbox = PingConfigInbox()
    for raw in [b"{", b"[]", b" "*513, b'{"seq":true}', b'{"seq":-1}']:
        inbox.receive(packet(raw))
        assert inbox.apply_next(None)["reason"] == "invalid"
    inbox.receive(packet(b'{"seq":1,"gain_setting":1}'))
    assert inbox.apply_next(SimpleNamespace(_ping360=None))["reason"] == "disabled"
    assert inbox.apply_next(None) is None


def test_native_reset_and_sensor_config_are_visible_at_tick_boundaries():
    scene = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    runtime = SensorRuntime(model, lambda *args: None, sensor_hz=100.)
    # Capture the same dictionaries passed to Zenoh without binding a port.
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._epoch = -1
    wire._battery_due_ns = 0
    wire._inbox = PingConfigInbox()
    events = []
    wire._send = lambda key, value: events.append((key, value))
    wire.close = lambda: None
    runtime.native_sensors = wire
    try:
        for raw in [b'{"seq":1,"num_steps":2}', b'{"seq":1,"num_steps":3}',
                    b'{"seq":2,"requested_range_m":NaN}', b'{"seq":3,"site_name":"fake"}']:
            wire._inbox.receive(packet(raw))
        assert runtime._ping360.settings.num_steps == 1
        for t in [0., .01, .02, .03, .03, 0.]:
            data.time = t
            runtime.publish(data)
        assert runtime._ping360.settings.num_steps == 2
        acks = [p for k, p in events if k == "ack/ping360"]
        assert [p.get("reason", "applied") for p in acks] == ["applied", "stale", "invalid", "invalid"]
        assert [p["epoch"] for k, p in events if k == "clock"] == [0, 0, 0, 0, 1]
        assert [p["epoch"] for k, p in events if k == "battery"] == [0, 1]
    finally:
        runtime.shutdown()
