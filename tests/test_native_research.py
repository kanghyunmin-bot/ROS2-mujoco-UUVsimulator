"""Physical mounting, no-lock, wire-format and Newton regression tests."""
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest

from bridge.ros2_dvl_beam_geometry import dvl_beam_geometry_from_mujoco
from bridge.dvl_a50_sensor_model import A50SensorModel, A50SensorConfig
from bridge.zenoh_sensors import measurements

SCENE = Path(__file__).resolve().parents[1]/"uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"


@pytest.fixture(scope="module")
def scene():
    return mj.MjModel.from_xml_path(str(SCENE))


def test_acoustic_mounts_and_visibility(scene):
    m = scene
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    b = m.body("base_link").id
    sonar, dvl = m.site("ping360_site").id, m.site("dvl_site").id
    for site, sign in ((sonar, 1), (dvl, -1)):
        np.testing.assert_allclose(m.site_pos[site, :2], [0, 0])
        assert sign*m.site_pos[site, 2] > .139
        np.testing.assert_allclose(d.site_xmat[site].reshape(3, 3)[:, 2], [0, 0, sign])
    owner = SimpleNamespace(_dvl_site_id=dvl, _base_id=b, model=m,
                            _dvl_sensor_model=A50SensorModel(A50SensorConfig()))
    ranges, incidence = dvl_beam_geometry_from_mujoco(owner, d)
    expected = d.site_xpos[dvl, 2] + 5
    np.testing.assert_allclose(np.array(ranges)*incidence, expected, atol=1e-5)
    # Include the complete hull, including rotor meshes, when checking occlusion.
    mask = np.array([1, 1, 1, 1, 1, 0], np.uint8)
    hit = np.array([-1], np.int32)
    for theta in np.arange(400)*np.pi/200:
        for el in np.deg2rad([-12.5, 0., 12.5]):
            ray = np.array([np.cos(theta)*np.cos(el), np.sin(theta)*np.cos(el), np.sin(el)])
            length = mj.mj_ray(m, d, d.site_xpos[sonar], ray, mask, 1, -1, hit)
            assert length < 0 or m.geom_bodyid[hit[0]] == 0
    for ray in owner._dvl_sensor_model.directions_frd:
        direction = d.site_xmat[dvl].reshape(3, 3) @ ray
        assert mj.mj_ray(m, d, d.site_xpos[dvl], direction, mask, 1, -1, hit) > 0.
        assert hit[0] == m.geom("pool_floor").id


def test_wire_never_uses_truth_or_invalid_velocity():
    def delivery(**kv):
        return SimpleNamespace(capture_time_s=1., arrival_time_s=1.1, sample=SimpleNamespace(**kv))
    owner = SimpleNamespace(_dvl_sensor_new_deliveries=[
        delivery(velocity_valid=False, measured_velocity_frd_mps=None,
                 altitude_estimate_m=7., true_velocity_frd_mps=[123.]*3),
        delivery(velocity_valid=True, measured_velocity_frd_mps=[np.nan]*3,
                 altitude_estimate_m=7., true_velocity_frd_mps=[123.]*3)])
    state = SimpleNamespace(imu_sensor_deliveries=[delivery(orientation_wxyz=[123.]*4,
        linear_acceleration_mps2=[0., 0., 9.8], angular_velocity_rad_s=[0.]*3)],
        bar30_sensor_deliveries=[delivery(true_pressure_pa=123., measured_pressure_pa=105000.)])
    packets = list(measurements(owner, state))
    assert len(packets) == 4 and '123.' not in repr(packets)
    assert all(not d["valid"] and d["velocity_frd_m_s"] is None and d["altitude_m"] is None
               for key, d in packets if key == "dvl")


def test_newton_single_step_actuation_contact_and_rotated_wrench(scene):
    pytest.importorskip("newton")
    from physics.newton_step import NewtonStep
    m = scene
    step = NewtonStep(mj, m)
    for case in ("thrusters", "contact", "wrench"):
        a, b = mj.MjData(m), mj.MjData(m)
        for d in (a, b):
            if case == "thrusters":
                d.ctrl[:] = [1, -1, 2, -3, 4, 1]
            if case == "contact":
                d.qpos[2] = -4.91
            if case == "wrench":
                d.qpos[3:7] = .5
                d.qvel[:6] = [.2, .1, .03, 1., -.5, 1.]
                d.xfrc_applied[m.body("base_link").id] = [3, 4, 5, .6, .1, .2]
            mj.mj_forward(m, d)
        mj.mj_step(m, a)
        step.mj_step(m, b)
        assert b.time == m.opt.timestep
        np.testing.assert_allclose(a.qvel[:6], b.qvel[:6], atol=1e-5)


def test_no_bottom_and_no_raw_fallback():
    from bridge.ros2_bridge import Ros2Bridge
    from bridge.ros2_sitl_sensor_dvl_state import _dvl_site_velocity_body_bmj
    m = mj.MjModel.from_xml_path(str(SCENE))
    m.opt.density = 0.0
    m.geom_group[m.geom_bodyid == 0] = 5
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    packets = []

    class Receiver:
        def publish(self, owner, state, data, general_due):
            packets.extend(measurements(owner, state))

        def close(self):
            pass

    b = Ros2Bridge(m, lambda *args: None, enable_ros=False, sensor_hz=100., enable_ping360=False)
    b.native_sensors = Receiver()
    try:
        assert b._bar30_water_density == 1000.
        with pytest.raises(ValueError, match="site velocity"):
            _dvl_site_velocity_body_bmj(b, d, None, None)
        for i in range(101):
            d.time = i*.01
            b.publish(d)
        dvl = [p for k, p in packets if k == "dvl"]
        assert dvl and all(not p["valid"] and p["velocity_frd_m_s"] is None for p in dvl)
    finally:
        b.shutdown()


def test_native_cadence_is_independent_of_ros_display_rate():
    import run_uuv_mujoco
    from sim.runtime.ros_bridge_launch_config import ros_bridge_kwargs_from_args
    args = run_uuv_mujoco.build_parser().parse_args(["--zenoh", "--ros2-sensor-hz", "60"])
    def rate():
        return ros_bridge_kwargs_from_args(args=args, model=None, command_callback=lambda *a: None,
                                           cmd_limit=1.)["sensor_hz"]
    assert rate() == 100
    args.zenoh = False
    assert rate() == 60


def test_acoustic_devices_out_of_water_and_reentry(scene):
    from bridge.ros2_publish_ping360_sample_cache import submerged_profile
    from bridge.ros2_bridge import Ros2Bridge
    b = Ros2Bridge(scene, lambda *args: None, enable_ros=False, sensor_hz=100.)
    d = mj.MjData(scene)
    try:
        mj.mj_forward(scene, d)
        assert submerged_profile(b, d, 0.) is not None
        d.qpos[2] = .4
        mj.mj_forward(scene, d)
        assert submerged_profile(b, d, 1.) is None
        ranges, _ = dvl_beam_geometry_from_mujoco(b, d)
        assert all(r is None for r in ranges)
        d.qpos[2] = -1.
        mj.mj_forward(scene, d)
        assert submerged_profile(b, d, 8.).sim_time_s == 8.
    finally:
        b.shutdown()


def test_newton_neutral_buoyancy_includes_rotors():
    pytest.importorskip("newton")
    from physics.newton_step import NewtonStep
    m = mj.MjModel.from_xml_path(str(SCENE))
    m.opt.viscosity = m.opt.density = 0.
    b = m.body("base_link").id
    step, d = NewtonStep(mj, m), mj.MjData(m)
    d.xfrc_applied[b, 2] = -m.body_subtreemass[b] * m.opt.gravity[2]
    for _ in range(2000):
        step.mj_step(m, d)
    assert abs(d.qvel[2]) < 2.e-6
