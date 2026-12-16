"""Native FCU delivery stays immediate even when observer work spans ticks."""
from types import SimpleNamespace

import numpy as np
import pytest


def _run(simulator, staged, device=None, *, graph=None, mode=None, sparse=False, dvl=False, commands=False):
    from bridge.sensor_runtime import SensorRuntime
    from bridge.zenoh_sensors import SensorPublisher
    from bridge.ping360_inbox import PingConfigInbox

    sim = (simulator("--engine", "mujoco") if graph is None else
           simulator("--engine", "newton-mujoco", "--device", "cuda",
                     "--cuda-graph" if graph else "--no-cuda-graph"))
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
    if mode in ("shadow", "static", "split", "phased"):
        from sim.scheduling import Calendar
        owner.schedule = Calendar(mode)
        wire._schedule_ping = owner.schedule.split_ping
        if mode == "phased":
            from bridge.observation_phases import ObservationPhases
            owner._observation_phases = ObservationPhases(owner, wire)
    if graph is not None:
        import mujoco
        driver = sim.steps.step_runtime.mujoco
        driver._during_integration = wire._flush_ping
        wire._overlap_ping = True
        plant = mujoco.MjData(sim.model)
    if device is not None:
        updates = []
        geometry = owner.sensor_input.geometry

        def record_geometry(data):
            updates.append(data.time)
            return geometry(data)

        owner.sensor_input.geometry = record_geometry
        owner._dvl_device_emulator_enabled = True
        owner._dvl_device_emulator = device
    if dvl:
        from bridge.dvl_worker import DvlWorker
        owner._dvl_worker = worker = DvlWorker()
    build = owner._build_and_send_sitl_sensor_snapshot

    def capture(data):
        frames.append(data.time)
        return build(data)

    owner._build_and_send_sitl_sensor_snapshot = capture
    try:
        d = sim.data
        ticks = ([*range(401), 400, *range(21)] if mode
                 else [*range(352), 400, 400, 0, 5, 10, 15, 20])
        if sparse:
            # A sparse call just after a staged general release must flush its
            # pending ping before the next geometry copy.
            ticks = [*range(341), 400, 400, 0, 5, 10, 15, 20]
        for index, i in enumerate(ticks):
            if graph is not None and wire._pending_ping is not None and i != 400:
                # Launch a real integration on a separate plant buffer while
                # replaying identical captured sensor poses in both runs.
                driver.prepare(plant, False, 0.)
                driver.mj_step(sim.model, plant)
                assert wire._pending_ping is None
            d.time = i * .0005
            d.qpos[0] = .02 * np.sin(i)
            d.qvel[:6] = np.array([.3, -.2, -.1, .02, .01, .03]) * np.cos(i)
            if commands and index == 200:
                device.dead_reckoning_reset_count += 1
                device.gyro_calibration_count += 1
            owner.publish(d)
            if i == 0 and len(frames) == 1:
                if device is not None:
                    assert bool(wire._pending_ping) == (graph is not None or mode == "split")
                assert bool(wire._pending_snapshot) == staged
                assert (len(sent) == 0) == staged
            if index == 1:
                assert wire._pending_snapshot is None and sent
                assert frames == [0.]
                assert bool(wire._pending_ping) == staged
    finally:
        owner.shutdown()
    if dvl:
        assert owner._dvl_worker is None
        assert not worker.thread.is_alive()
        assert worker.completed > 1
        assert worker.measured > 0
    assert wire._pending_snapshot is None and wire._pending_ping is None
    assert {k for k, _ in sent} >= {"imu", "bar30", "dvl", "ping360", "battery", "clock"}
    if device is not None:
        assert 0 < len(updates) < len(frames)
    return frames, sent


def test_same_packet_payloads_at_original_capture_times_including_reset_and_close(simulator):
    immediate = _run(simulator, False)
    staged = _run(simulator, True)
    assert staged == immediate


@pytest.mark.parametrize("graph", [False, True])
def test_cuda_overlap_preserves_ping_payload_and_capture_order(simulator, graph):
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    device = SimpleNamespace(
        dead_reckoning_reset_count=0, gyro_calibration_count=0, stop=lambda: None,
        publish_velocity=lambda *args: None, publish_position=lambda *args, **kwargs: None,
    )
    assert _run(simulator, False, device, graph=graph) == _run(simulator, False, device)


def test_device_reports_and_native_measurements_share_capture(simulator):
    velocity, position = [], []
    device = SimpleNamespace(
        dead_reckoning_reset_count=0, gyro_calibration_count=0, stop=lambda: None,
        publish_velocity=lambda sample, period: velocity.append((sample, period)),
        publish_position=lambda packet, **kw: position.append(packet),
    )
    original = _run(simulator, False)
    frames, packets = _run(simulator, False, device)
    assert (frames, packets) == original
    assert velocity and position
    reports = [value for key, value in packets if key == "dvl"]
    assert len(velocity) == len(reports)
    for (sample, period), payload in zip(velocity, reports):
        assert period == pytest.approx(.1)
        assert bool(sample.velocity_valid) == payload["valid"]
        if sample.velocity_valid:
            np.testing.assert_array_equal(sample.measured_velocity_frd_mps, payload["velocity_frd_m_s"])


def test_overwrite_is_rejected():
    from bridge.zenoh_sensors import SensorPublisher
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._pending_snapshot = object()
    with pytest.raises(RuntimeError, match="pending"):
        wire._stage_snapshot(None, None, None, None, None, None)


def test_spin_reserve_is_opt_in_and_cannot_extend_step(monkeypatch):
    from sim.runtime.headless_loop_runtime import _spin_reserve

    monkeypatch.delenv("UUV_STEP_SPIN_US", raising=False)
    assert _spin_reserve(.0005) == 0.
    monkeypatch.setenv("UUV_STEP_SPIN_US", "125")
    assert _spin_reserve(.0005) == pytest.approx(.000125)
    with pytest.raises(ValueError):
        _spin_reserve(.0001)
    for bad in ("501", "nan", "inf", "-1"):
        monkeypatch.setenv("UUV_STEP_SPIN_US", bad)
        with pytest.raises(ValueError):
            _spin_reserve(.001)


@pytest.mark.parametrize("reserve", [0, 120, 500])
def test_pacing_retains_step_and_sensor_counts(monkeypatch, reserve):
    from sim.runtime import headless_loop_runtime as loop

    class Clock:
        now = 0.

        def perf_counter(self):
            self.now += .000001
            return self.now

        def sleep(self, duration):
            assert duration >= 0
            self.now += duration

    monkeypatch.setenv("UUV_STEP_SPIN_US", str(reserve))
    monkeypatch.delenv("UUV_STEP_TRACE", raising=False)
    clock = Clock()
    monkeypatch.setattr(loop, "time", clock)
    calls = []
    loop.run_headless_loop(stop_event=SimpleNamespace(is_set=lambda: False),
                           max_steps=40, viewer_controls=SimpleNamespace(enable_pause=False),
                           timestep=.0005, ros2_sensor_hz=100.,
                           run_step=lambda paused, due: calls.append((clock.now, paused, due)))
    assert len(calls) == 40 and not any(p for _, p, _ in calls)
    assert [i for i, frame in enumerate(calls) if frame[2]] == [0, 20]
    np.testing.assert_allclose([t for t, _, _ in calls], np.arange(40)*.0005, atol=4.e-6)

def test_scheduled_cpu_sonar_preserves_device_stream_and_capture_times(simulator):
    def run(mode):
        reports = []
        device = SimpleNamespace(
            dead_reckoning_reset_count=0, gyro_calibration_count=0, stop=lambda: None,
            publish_velocity=lambda sample, dt: reports.append(("velocity", sample, dt)),
            publish_position=lambda packet, **kwargs: reports.append(("position", packet, kwargs)),
        )
        return _run(simulator, False, device, mode=mode), reports

    baseline = run("legacy")
    assert {record[0] for record in baseline[1]} == {"position", "velocity"}
    assert run("shadow") == baseline
    assert run("static") == baseline
    assert run("split") == baseline
    assert run("phased") == baseline


def test_sparse_staged_capture_is_flushed_before_reusing_geometry(simulator):
    assert _run(simulator, True, sparse=True) == _run(simulator, False, sparse=True)

@pytest.mark.parametrize("tcp", [True, False])
def test_a50_worker_matches_static_including_commands_pause_and_rewind(simulator, tcp):
    def run(enabled, mode="static"):
        reports = []
        device = SimpleNamespace(
            dead_reckoning_reset_count=0, gyro_calibration_count=0, stop=lambda: None,
            publish_velocity=lambda sample, dt: reports.append(("velocity", sample, dt)),
            publish_position=lambda packet, **kw: reports.append(("position", packet, kw)),
        ) if tcp else None
        output = _run(simulator, False, device, mode=mode, dvl=enabled, commands=tcp)
        if tcp:
            assert {r[0] for r in reports} == {"position", "velocity"}
        return output, reports

    assert run(True) == run(False)
    assert run(False, "phased") == run(False)
