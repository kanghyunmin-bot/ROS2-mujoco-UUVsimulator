"""Exercise acquisition, delayed wire delivery and interruption boundaries."""
from types import SimpleNamespace

import pytest

from bridge.ping360_inbox import PingConfigInbox
from bridge.sensor_runtime import SensorRuntime
from bridge.zenoh_sensors import SensorPublisher
from sim.scheduling import attach


@pytest.fixture(params=["phased", "balanced"])
def phased(simulator, request):
    sim = simulator("--engine", "mujoco", "--profile", "bluerov2_cad")
    owner = SensorRuntime(sim.model, lambda *_: None, sensor_hz=100.)
    owner.enable_sitl = True
    wire = owner.native_sensors = SensorPublisher.__new__(SensorPublisher)
    wire._epoch, wire._battery_due_ns = -1, 0
    wire._stage_native = False
    wire._pending_snapshot = wire._pending_ping = None
    wire.session = SimpleNamespace(close=lambda: None)
    wire.count = {}
    wire._inbox = PingConfigInbox()
    sent = []
    wire._send = lambda key, value: sent.append((key, value, sim.data.time))
    args = SimpleNamespace(sitl=True, engine="newton-mujoco", zenoh=True, device="cpu",
                           profile="bluerov2_cad", thruster_loop_hz=100)
    attach(request.param, args, sim.model, owner, False, 400)
    sim.data.qpos[2] = -1.1

    def tick(i):
        sim.data.time = i * .0005
        owner.publish(sim.data)

    try:
        yield owner, tick, sent, sim.data
    finally:
        owner.shutdown()


def test_release_once_from_original_pose_with_config_ack(phased):
    owner, tick, sent, plant = phased
    wire = owner.native_sensors
    wire._inbox._pending.append(b'{"seq":1,"gain_setting":1}')
    tick(0)
    assert [key for key, _, _ in sent] == ["clock", "battery", "ack/ping360"]
    assert sent[-1][1]["ok"]
    tick(0)
    plant.qpos[2] = 2.0
    tick(1)
    tick(1)
    tick(2)
    assert not any(key == "ping360" for key, _, _ in sent)
    tick(3)
    tick(3)
    assert [(msg["capture_s"], now) for k, msg, now in sent if k == "ping360"] == [(0., .0015)]
    assert owner._observation_phases.next_phase is None


def test_pending_capture_is_drained_on_rewind_and_origin_reset(phased):
    owner, tick, sent, _ = phased
    tick(20)
    tick(21)
    tick(0)
    assert [key for key, _, _ in sent if key in ("clock", "ping360")] == [
        "clock", "ping360", "clock"]
    assert [msg["epoch"] for key, msg, _ in sent if key == "clock"] == [0, 1]
    owner.reset_odometry(scene_reset=True)
    assert owner._observation_phases.next_phase is None
    for i in range(1, 6):
        tick(i)
    assert [msg["capture_s"] for key, msg, _ in sent if key == "ping360"] == [.01, 0.]


def test_overwritten_scene_and_out_of_order_work_fail_closed(phased):
    owner, tick, _, _ = phased
    tick(0)
    phases = owner._observation_phases
    with pytest.raises(RuntimeError, match="overwrite"):
        phases.capture(None, None, 0., False)
    with pytest.raises(RuntimeError, match="Unexpected"):
        phases.run(owner.schedule.DELIVER)
    owner.sensor_input.scene.time = 1.
    with pytest.raises(RuntimeError, match="overwritten"):
        tick(1)
    phases.drain()
    assert phases.failed


def test_delivery_failure_is_not_retried_at_shutdown(phased):
    owner, tick, _, _ = phased
    tick(0)
    tick(1)
    tick(2)
    attempted = []

    def fail(sample):
        attempted.append(sample.sim_time_s)
        raise RuntimeError("send failed")

    owner.native_sensors._send_ping = fail
    with pytest.raises(RuntimeError, match="send failed"):
        tick(3)
    owner.shutdown()
    assert attempted == [0.]


def test_ready_measurements_do_not_wait_for_the_next_ping(phased):
    owner, tick, sent, _ = phased
    for i in range(2001):
        tick(i)
    ready = [(key, now) for key, _, now in sent if key in ("bar30", "dvl", "imu")]
    assert any(key == "dvl" for key, _ in ready)
    # Default transport delays fall between A50 captures. The original
    # delivery slots are FCU ticks, even when a new sonar scan starts.
    assert all(round(stamp / .0005) % 5 == 0 for _, stamp in ready)
    assert any(round(stamp / .0005) % 20 == 0 for _, stamp in ready)


def test_scan_uses_free_model_slot_without_moving_the_release(phased, monkeypatch):
    owner, tick, sent, plant = phased
    wire = owner.native_sensors
    sample_ping = wire._sample_ping
    calls = []

    def sample(bridge, scene, stamp):
        calls.append((round(stamp * 2000), round(plant.time * 2000)))
        return sample_ping(bridge, scene, stamp)

    monkeypatch.setattr(wire, "_sample_ping", sample)
    for i in range(204):
        tick(i)
    scan_tick = 3 if owner.schedule.balanced else 1
    assert calls == [(i, i + (scan_tick if i % 200 == 0 else 2)) for i in range(0, 201, 20)]
    emitted = [round(now * 2000) for key, _, now in sent if key == "ping360"]
    assert emitted and all(i % 20 == 3 for i in emitted)


def test_acoustic_inputs_are_frozen_before_ray_preparation(phased, monkeypatch):
    import mujoco
    import numpy as np

    owner, tick, _, plant = phased
    scene = owner.sensor_input.scene
    forward = mujoco.mj_fwdPosition
    prepared = []

    def record(model, data):
        if data is scene:
            prepared.append((plant.time, data.time, data.qpos.copy()))
        forward(model, data)

    monkeypatch.setattr(mujoco, "mj_fwdPosition", record)
    poses = []
    for i in range(24):
        plant.qpos[2] = -1.0 - .01 * i
        if i % 20 == 0:
            poses.append(plant.qpos.copy())
        tick(i)
    assert len(prepared) == 2
    for i, (wall, captured, pose) in enumerate(prepared):
        assert captured == i * .01
        assert wall == pytest.approx(captured + (.0005 if owner.schedule.balanced else 0.))
        np.testing.assert_array_equal(pose, poses[i])
