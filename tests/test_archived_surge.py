"""Verify the constrained April diagnostic independently of the private data."""
import numpy as np
import pytest

from tools import replay_archived_surge as surge


def test_force_uses_received_motor_order_deadband_and_last_packet():
    surface = surge.measured_voltage_surface(dict(curves=[
        dict(voltage_v=20, pwm_us=[1100, 1500, 1900], force_n=[-4, 0, 4]),
    ]))
    rc = np.array([[0, *([1600] * 8)], [.001, *([1525] * 8)]])
    force = surge.inputs(rc, 0., 3, surface)
    np.testing.assert_allclose(force, [surge.SIGNS, surge.SIGNS, np.zeros(8)])
    for t in (-.01, 1.):
        with pytest.raises(ValueError, match="support"):
            surge.inputs(rc, t, 3, surface)
    rc[0, 1] = 1901
    with pytest.raises(ValueError, match="PWM"):
        surge.inputs(rc, 0., 3, surface)


def test_valid_dvl_endpoint_required():
    data = np.array([[0., .1, 0, 0, 0, 1], [.1, .3, 0, 0, 0, 1]])
    assert surge.endpoint(data, .05) == pytest.approx(.2)
    for invalid in (0., np.nan):
        data[0, 5] = invalid
        with pytest.raises(ValueError, match="DVL"):
            surge.endpoint(data, .05)


def test_constrained_vehicle_requires_the_correct_scene(tmp_path):
    path = tmp_path / "scene.xml"
    path.write_text("<mujoco><worldbody/></mujoco>")
    with pytest.raises(ValueError, match="base_link"):
        surge.vehicle(tmp_path, path, 15.)
