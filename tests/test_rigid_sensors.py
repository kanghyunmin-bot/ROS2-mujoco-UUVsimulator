"""Compare the independent sensor input with a loaded, rotating MJCF reference."""
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from bridge.sensor_runtime import SensorRuntime
from bridge.zenoh_sensors import SensorPublisher


SCENE = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"


def _scene_without_channels():
    spec = mj.MjSpec.from_file(str(SCENE))
    for sensor in list(spec.sensors):
        spec.delete(sensor)
    return spec.compile()


def _motion(model):
    data = mj.MjData(model)
    data.qpos[3:7] = np.array([4., 1., -2., 3.]) / np.sqrt(30.)
    data.qvel[:6] = [.4, -.2, .7, .6, -1., .9]
    data.xfrc_applied[model.body("base_link").id] = [2, -5, 85, 1, .1, -.4]
    mj.mj_forward(model, data)
    return data


def test_mount_inputs_match_independent_mjcf_channels():
    model = mj.MjModel.from_xml_path(str(SCENE))
    data = _motion(model)
    bridge = SensorRuntime(model, lambda *_: None)
    try:
        src = bridge.sensor_input
        inputs = src.capture(data)
        rot = data.xmat[bridge._base_id].reshape(3, 3)
        for sid, name, actual in (
            (bridge._imu_site_id, "imu_acc", inputs.specific_force_body),
            (bridge._imu_site_id, "imu_gyro", inputs.omega_body),
            (bridge._dvl_site_id, "dvl_vel_body", inputs.dvl_velocity_body),
        ):
            site = data.site_xmat[sid].reshape(3, 3)
            expected = rot.T @ site @ data.sensor(name).data
            np.testing.assert_allclose(actual, expected, atol=1e-9)
        np.testing.assert_allclose(inputs.bar_position_enu, data.sensor("depth_pos").data)
        data.sensordata[:] = np.nan
        np.testing.assert_allclose(src.capture(data).specific_force_body, inputs.specific_force_body)
        data.qacc[3] = np.nan
        with pytest.raises(ValueError, match="kinematics"):
            src.capture(data)
    finally:
        bridge.shutdown()


def test_zero_mjcf_channels_deliver_modeled_packets_and_handle_rewind():
    from bridge.ping360_inbox import PingConfigInbox
    model = _scene_without_channels()
    assert model.nsensor == 0
    data = mj.MjData(model)
    data.qvel[0] = .3
    data.xfrc_applied[1, 2] = -model.body_subtreemass[1] * model.opt.gravity[2]
    mj.mj_forward(model, data)
    bridge = SensorRuntime(model, lambda *_: None, sensor_hz=100.)
    wire = SensorPublisher.__new__(SensorPublisher)
    wire._epoch = -1
    wire._battery_due_ns = 0
    wire._inbox = PingConfigInbox()
    events = {}
    wire._send = lambda key, value: events.setdefault(key, []).append(value)
    wire.close = lambda: None
    bridge.native_sensors = wire
    try:
        bridge._sensor_slice = lambda *_: pytest.fail("MJCF channel read")
        for i in range(121):
            data.time = i * .01
            bridge.publish(data)
        assert len(events["imu"]) >= 55 and len(events["bar30"]) >= 10
        assert len(events["dvl"]) >= 10 and len(events["ping360"]) >= 100
        assert any(p["valid"] and .2 < p["velocity_frd_m_s"][0] < .4 for p in events["dvl"])
        assert any(p["pressure_pa"] > 110000. for p in events["bar30"])
        assert any(np.linalg.norm(p["gyro_rad_s"]) > 0. for p in events["imu"])
        assert any(p["arrival_s"] > p["capture_s"] for p in events["dvl"])
        assert all("orientation" not in p and "position" not in p for p in events["imu"])
        data.time = 0.
        bridge.publish(data)
        assert events["clock"][-1]["epoch"] == 1
        assert events["ping360"][-1]["capture_s"] == 0.
        model.geom_group[model.geom_bodyid == 0] = 5
        events["dvl"].clear()
        for i in range(1, 61):
            data.time = i * .01
            bridge.publish(data)
        assert any(not p["valid"] for p in events["dvl"])
        assert all(p["velocity_frd_m_s"] is None and p["altitude_m"] is None
                   for p in events["dvl"] if p["capture_s"] > .1)
    finally:
        bridge.shutdown()


def test_missing_mount_fails_and_a_rotated_dvl_uses_its_site():
    model = _scene_without_channels()
    dvl = model.site("dvl_site").id
    mj.mju_axisAngle2Quat(model.site_quat[dvl], np.array([1., 0., 0.]), 2.8)
    data = _motion(model)
    bridge = SensorRuntime(model, lambda *_: None)
    try:
        inputs = bridge.sensor_input.capture(data)
        velocity = bridge._dvl_body_frd_to_dvl_frd @ bridge._bmj_to_frd @ inputs.dvl_velocity_body
        reference = np.empty(6)
        mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_SITE, dvl, reference, 1)
        np.testing.assert_allclose(velocity, reference[3:], atol=1e-10)
    finally:
        bridge.shutdown()
    spec = mj.MjSpec.from_file(str(SCENE))
    for sensor in list(spec.sensors):
        spec.delete(sensor)
    spec.delete(spec.site("bar30_site"))
    with pytest.raises(ValueError, match="bar30_site"):
        SensorRuntime(spec.compile(), lambda *_: None)


@pytest.mark.skipif(not mj.__version__.startswith("4.1."), reason="Isolated Newton/MuJoCo 4.1 stack")
def test_converted_solver_advances_once_and_preserves_six_actuators_and_bottom_contact():
    pytest.importorskip("newton")
    from physics.newton_mujoco_step import NewtonMuJoCoStep
    model = mj.MjModel.from_xml_path(str(SCENE))
    model.opt.density = model.opt.viscosity = 0.
    step = NewtonMuJoCoStep(mj, model, SCENE)
    assert step.solver.mj_model.nsensor == 0
    for case in range(8):
        ref, data = mj.MjData(model), mj.MjData(model)
        for d in (ref, data):
            if case < 6:
                d.ctrl[case] = 4.
            elif case == 6:
                d.qpos[3:7] = [.5, .5, -.5, .5]
                d.qvel[:6] = [.25, -.04, .35, 1., -.1, .9]
                d.xfrc_applied[1] = [2., 3., 4., -.1, .2, .5]
            else:
                # Use the same representable initial penetration for both solvers.
                d.qpos[2] = float(np.float32(-4.91))
            mj.mj_forward(model, d)
        mj.mj_step(model, ref)
        step.mj_step(model, data)
        assert data.time == pytest.approx(model.opt.timestep)
        np.testing.assert_allclose(data.qpos[:7], ref.qpos[:7], atol=2e-6)
        np.testing.assert_allclose(data.qvel[:6], ref.qvel[:6], atol=1e-5)
        if case == 7:
            assert step.solver.mj_data.ncon > 0 and data.ncon > 0


def test_nonunit_mount_rotation_and_private_inputs():
    from bridge.rigid_sensors import BodyMotion, SensorMounts
    from bridge.ros2_math_quat import quat_wxyz_to_rotmat

    q = np.array([.7, -.1, .4, .3])
    q *= 1.000002 / np.linalg.norm(q)
    omega = np.array([.8, -.7, .2])
    alpha = np.array([.25, .1, -.6])
    g = np.array([0., 0., -9.81])
    offset = np.array([.25, -.05, .15])
    velocity = np.array([.91, .12, -.16])
    motion = BodyMotion(.125, np.zeros(3), q, velocity, omega, np.zeros(3), alpha, g)
    expected = quat_wxyz_to_rotmat(tuple(q))
    observed = SensorMounts(offset, -offset, offset).observe(motion)
    np.testing.assert_array_equal(observed.rotation, expected)
    np.testing.assert_array_equal(observed.specific_force_body, expected.T @ (-g) + (
        np.cross(alpha, offset) + np.cross(omega, np.cross(omega, offset))))
    np.testing.assert_array_equal(observed.dvl_velocity_body, expected.T @ velocity + np.cross(omega, -offset))
    np.testing.assert_array_equal(observed.bar_velocity_enu, velocity + expected @ np.cross(omega, offset))
    q[:] = omega[:] = 0.
    assert not observed.motion.quaternion_wxyz.flags.writeable
    assert observed.omega_body.tolist() == [.8, -.7, .2]
    np.testing.assert_array_equal(observed.rotation, expected)
