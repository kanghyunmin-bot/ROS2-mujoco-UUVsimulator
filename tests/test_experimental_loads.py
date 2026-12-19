"""Energy, frame and failure boundaries for the optional offline load paths."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from uuv_mujoco.sim.physics.experimental_loads import (
    AxialDisk, TensionLine, transfer_wrench,
)


def test_transfer_is_power_neutral():
    for v in np.random.default_rng(28).normal(size=(100, 6)):
        f = transfer_wrench(v, (-2., 4.))
        assert abs(v @ f) < 1.e-12
    assert not transfer_wrench(np.zeros(6), (2., 4.)).any()
    with pytest.raises(ValueError):
        transfer_wrench(np.zeros(6), (np.nan, 1.))


def test_line_geometry_velocity_and_slack():
    line = TensionLine((0., 2., 0.), (-.2, 0., 0.), 1., 100., 10., 150.)
    at = np.array([.2, 0., 0.])
    force, moment = line.wrench(at, np.eye(3), np.zeros(3), np.zeros(3))
    np.testing.assert_allclose(force, [0., 100., 0.])
    np.testing.assert_allclose(moment, [0., 0., -20.])
    f, _ = line.wrench(at, np.eye(3), np.zeros(3), [0., 0., 2.])
    assert f[1] == pytest.approx(104.)
    for loc, speed in [([.2, 1.5, 0.], -50.), ([.2, 0., 0.], 50.)]:
        np.testing.assert_allclose(line.wrench(loc, np.eye(3), [0., speed, 0.], np.zeros(3)), 0.)
    assert line.wrench(at, np.eye(3), [0., -100., 0.], np.zeros(3))[0][1] == 150.
    with pytest.raises(ValueError):
        TensionLine((0., 0., 0.), (0., 0., 0.), -1., 1., 1., 1.)


def test_line_rotation_covariance():
    R = Rotation.from_euler('xyz', [.3, -.4, .5]).as_matrix()
    a, r = np.array([1., 2., .6]), np.array([-.1, .05, .02])
    x, v, omega = np.array([.2, .1, .6]), np.array([.3, -.4, .2]), np.array([.2, .5, -.1])
    def sample(A):
        return TensionLine(A @ a, r, 1., 20., 3., 80.).wrench(A @ x, A, A @ v, omega)
    np.testing.assert_allclose(sample(R), np.asarray(sample(np.eye(3))) @ R.T, atol=1.e-12)


def test_disk_sign_and_bounds():
    disk = AxialDisk(.076, 1000., .35)
    assert disk.multiplier(0., -1.) == 1.
    assert disk.multiplier(-20., -1.) == disk.multiplier(20., 1.) < 1.
    assert disk.multiplier(20., -1.) > 1.
    assert disk.multiplier(20., 0.) == 1.
    assert disk.multiplier(20., 1.e6) == .45
    assert disk.multiplier(20., -1.e6) == 1.20
    with pytest.raises(ValueError):
        disk.multiplier(20., float('nan'))
    with pytest.raises(ValueError):
        AxialDisk(0., 1000., .35)


def test_no_double_inflow_even_at_neutral():
    from types import SimpleNamespace
    from sim.runtime.thruster_actuator_inflow import force_with_local_inflow

    with pytest.raises(ValueError, match="Only one"):
        force_with_local_inflow(
            SimpleNamespace(axial_disk=AxialDisk(.076, 1000., .35)),
            name="yaw_rf", aid=0, sid=0, base_id=1, base_rot=np.eye(3),
            static_force_n=0., command_fraction=0., config=SimpleNamespace(enabled=True),
        )
