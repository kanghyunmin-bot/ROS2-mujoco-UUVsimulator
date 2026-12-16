"""Verify the A50 beam handoff independently of the TCP service thread."""
import threading
from types import SimpleNamespace

import numpy as np
import pytest

from bridge import dvl_worker
from bridge.ros2_dvl_beam_geometry import dvl_beam_geometry_from_mujoco
from bridge.sensor_runtime import SensorRuntime


def test_dvl_worker_requires_static_cpu():
    for mode, device, value in (("legacy", "cpu", "1"), ("shadow", "cpu", "1"),
                                ("split", "cpu", "1"), ("static", "cuda", "1"),
                                ("static", "cpu", "2")):
        with pytest.raises(ValueError, match="UUV_DVL_WORKER"):
            dvl_worker.validate_dvl_worker(value, mode, device)
    dvl_worker.validate_dvl_worker("1", "static", "cpu")


def test_same_tick_rays_and_exclusive_scene(simulator, monkeypatch):
    sim = simulator("--engine", "mujoco")
    owner = SensorRuntime(sim.model, lambda *_: None, sensor_hz=100.)
    on_main = threading.get_ident()
    started, release = threading.Event(), threading.Event()
    original = dvl_worker.cast_beams

    def controlled(query):
        assert threading.get_ident() != on_main
        if query is None:
            return original(query)
        assert query.scene is owner.sensor_input.scene
        assert query.scene is not sim.data
        started.set()
        assert release.wait(3)
        return original(query)

    monkeypatch.setattr(dvl_worker, "cast_beams", controlled)
    w = dvl_worker.DvlWorker()
    try:
        sim.data.time = .12
        sim.data.qpos[2] = -1.1
        scene = owner.sensor_input.geometry(sim.data)
        expected = dvl_beam_geometry_from_mujoco(owner, scene)
        assert any(r is not None for r in expected[0])
        w.submit(owner, scene)
        assert started.wait(3)
        with pytest.raises(RuntimeError, match="pending"):
            w.submit(owner, scene)
        sim.data.qpos[2] += .4
        release.set()
        assert w.collect(scene.time)[0] == expected
        with pytest.raises(RuntimeError, match="pending"):
            w.collect(scene.time)
        owner._surface_height_sampler = lambda pos, stamp: -10.
        w.submit(owner, scene)
        assert w.collect(scene.time)[0] == ((None,) * 4, (0.,) * 4)
    finally:
        release.set()
        w.close()
        owner.shutdown()
    assert not w.thread.is_alive()


def test_error_and_stale_capture_are_never_published(simulator, monkeypatch):
    sim = simulator("--engine", "mujoco")
    owner = SensorRuntime(sim.model, lambda *_: None)
    owner._surface_height_sampler = lambda pos, stamp: 100.
    scene = owner.sensor_input.geometry(sim.data)
    w = dvl_worker.DvlWorker()
    try:
        w.submit(owner, scene)
        with pytest.raises(RuntimeError, match="stamp"):
            w.collect(scene.time + .0005)
        monkeypatch.setattr(dvl_worker, "cast_beams", lambda _: 1 / 0)
        w.submit(owner, scene)
        with pytest.raises(RuntimeError, match="failed") as error:
            w.collect(scene.time)
        assert isinstance(error.value.__cause__, ZeroDivisionError)
    finally:
        w.close()
        owner.shutdown()


def test_velocity_solve_uses_worker_once_per_regular_capture(simulator, monkeypatch):
    from bridge.sensor_snapshot import _advance_a50

    sim = simulator("--engine", "mujoco")
    monkeypatch.setenv("ROS2_UUV_DVL_SENSOR_CLOCK_OFFSET_S", ".004")
    monkeypatch.setenv("ROS2_UUV_DVL_SENSOR_CLOCK_DRIFT_PPM", "20")
    owner = SensorRuntime(sim.model, lambda *_: None)
    velocity = np.array([.32, -.12, .08])
    snapshot = SimpleNamespace(gyro_bmj=np.zeros(3), dvl_vel_body_bmj=velocity)
    samples = []
    measure = owner._dvl_sensor_model.sample

    def record(*args, **kw):
        sample = measure(*args, **kw)
        samples.append((threading.get_ident(), sample))
        return sample

    monkeypatch.setattr(owner._dvl_sensor_model, "sample", record)
    w = dvl_worker.DvlWorker()
    main = threading.get_ident()
    try:
        for stamp in (0., .1, .2, 0., .1):
            sim.data.time = stamp
            w.begin_tick(owner, sim.data, velocity)
            assert w.pending
            _advance_a50(owner, owner.sensor_input.scene, stamp, snapshot, True, w)
            assert not w.pending
        assert w.measured == 3 and w.completed == 5
        assert [thread for thread, _ in samples] == [main, w.thread.ident, w.thread.ident, main, w.thread.ident]
        assert samples[0:2] == samples[3:]
        assert samples[1][1].time_of_validity_us == 104002
    finally:
        w.close()
        owner.shutdown()
