"""A completed integration must provide fresh inputs for the next hull load."""

import mujoco as mj
import numpy as np
import pytest


@pytest.mark.parametrize("engine", ["mujoco", "newton-mujoco"])
def test_load_pose_and_com_velocity_are_current_after_one_step(simulator, engine):
    sim = simulator("--engine", engine, "--profile", "bluerov2_cfd")
    m, d = sim.model, sim.data
    d.qvel[:6] = [.3, -.4, -.2, .6, .5, -.3]
    mj.mj_forward(m, d)
    sim.steps.run_step(False, publish_ros=False)
    assert d.time == pytest.approx(m.opt.timestep)
    ref = mj.MjData(m)
    ref.qpos[:] = d.qpos
    ref.qvel[:] = d.qvel
    mj.mj_forward(m, ref)
    for field in ("xpos", "xmat", "xipos", "site_xpos", "cvel"):
        np.testing.assert_allclose(getattr(d, field), getattr(ref, field), rtol=0, atol=1e-12, err_msg=field)


def test_dvl_batch_matches_scalar_normals_ranges_and_misses(simulator):
    from bridge.ros2_dvl_beam_geometry import DVL_RAY_GEOM_GROUPS, dvl_beam_geometry_from_mujoco
    from bridge.sensor_runtime import SensorRuntime

    sim = simulator("--engine", "mujoco")
    m, d = sim.model, sim.data
    bridge = SensorRuntime(m, lambda *_: None)
    try:
        for quat in ([1., 0., 0., 0.], [1., .25, .3, -.15], [0., 1., 0., 0.]):
            d.qpos[3:7] = np.array(quat) / np.linalg.norm(quat)
            mj.mj_forward(m, d)
            ranges, cosines = dvl_beam_geometry_from_mujoco(bridge, d)
            rotation = d.xmat[bridge._base_id].reshape(3, 3) @ (
                bridge._dvl_body_frd_to_dvl_frd @ bridge._bmj_to_frd).T
            for v, distance, cosine in zip(bridge._dvl_sensor_model.directions_frd, ranges, cosines, strict=True):
                direction = rotation @ v
                direction /= np.linalg.norm(direction)
                normal = np.zeros(3)
                hit = mj.mj_ray(m, d, d.site_xpos[bridge._dvl_site_id], direction,
                                DVL_RAY_GEOM_GROUPS, True, bridge._base_id, np.empty(1, np.int32), normal)
                if hit < 0:
                    assert distance is None and cosine == 0
                else:
                    assert distance == pytest.approx(hit, abs=1e-11)
                    assert cosine == pytest.approx(abs(direction @ normal / np.linalg.norm(normal)), abs=1e-11)
    finally:
        bridge.shutdown()


def test_sitl_ping_uses_original_geometry_and_flushes_before_next_capture(simulator, monkeypatch):
    from bridge.sensor_runtime import SensorRuntime
    from bridge.zenoh_sensors import SensorPublisher
    from bridge.ping360_inbox import PingConfigInbox
    from types import SimpleNamespace

    sim = simulator("--engine", "mujoco")
    owner = SensorRuntime(sim.model, lambda *_: None, sensor_hz=100.)
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._epoch, wire._battery_due_ns, wire._pending_ping = -1, 0, None
    wire.count = {}
    wire._inbox = PingConfigInbox()
    wire._send = lambda *_: None
    wire.session = SimpleNamespace(close=lambda: None)
    owner.native_sensors = wire
    owner.enable_sitl = True  # No socket or firmware in this fixture.
    seen = []
    monkeypatch.setattr("bridge.zenoh_sensors.submerged_profile",
                        lambda _, d, t: seen.append((d.qpos[0], d.time, t)))
    try:
        d = sim.data
        d.qpos[0], d.time = 1., .01
        owner.publish(d)
        assert wire._pending_ping and not seen
        d.qpos[0], d.time = 2., .0105
        owner.publish(d)
        assert seen == [(1., .01, .01)]
        assert owner._fcu_last_pub_t == .01
        d.time = .02
        owner.publish(d)
        assert wire._pending_ping
        d.time = 0.
        owner.publish(d)
        assert seen[-1] == (2., .02, .02)
        wire._flush_ping()
        assert seen[-1] == (2., 0., 0.)
        assert len(seen) == 3
    finally:
        owner.enable_sitl = False
        owner.shutdown()


def test_transport_is_separate_from_modeled_delay():
    import struct
    from types import SimpleNamespace
    from tools.station_observations import Delivery

    monitor = Delivery()
    packet = dict(seq=0, capture_s=1., arrival_s=1.002)
    sent = SimpleNamespace(to_bytes=lambda: struct.pack("!Q", 1000000000))
    monitor.record("imu", packet, attachment=sent, received_s=1.000125)
    result = monitor.report()["imu"]
    assert result["modeled_median_ms"] == pytest.approx(2.)
    assert result["transport_p99_ms"] == pytest.approx(.125)
    with pytest.raises(ValueError, match="transport delay"):
        monitor.record("imu", packet, attachment=sent, received_s=.9)


def test_sonar_gaussian_weights_match_uncached_at_profile_edges():
    from types import SimpleNamespace
    from bridge.ping360_profile_signal import accumulate_return

    for duration in (1., 11., 127., 500.):
        s = SimpleNamespace(range_resolution_m=.015, speed_of_sound_mps=1480., transmit_duration_us=duration)
        sigma = max(.75, 1480. * duration * 1e-6 / 2 / .015)
        radius = min(12, int(np.ceil(3 * sigma)))
        for center in (0, 1, 16, 31, 32):
            actual = np.zeros(33)
            accumulate_return(actual, center * .015, 45., s)
            indices = np.arange(33) - center
            expected = np.where(abs(indices) <= radius, 45. * np.exp(-.5 * (indices / sigma) ** 2), 0.)
            np.testing.assert_array_equal(actual, expected)
