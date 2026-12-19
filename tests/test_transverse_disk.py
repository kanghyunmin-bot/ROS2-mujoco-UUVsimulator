"""Power, frame and motor-order tests for the optional transverse water load."""
from types import SimpleNamespace

import numpy as np
import pytest

from physics.thruster_mapping import BLUEROV2_SERVO_MAP as CHANNELS
from sim.physics.transverse_disk import TransverseDiskDrag
from sim.runtime.underwater_hydrodynamics_custom import apply_custom_hydrodynamics

CENTER = np.array([0., 0., .011])
SITES = np.array([[.1355, -.1, 0.], [.1355, .1, 0.], [-.1475, -.1, 0.],
                  [-.1475, .1, 0.], [.0025, -.1105, .0675], [.0025, .1105, .0675]])
A = 2.**-.5
AXES = np.array([[-A, -A, 0.], [-A, A, 0.], [A, -A, 0.], [A, A, 0.],
                 [0., 0., -1.], [0., 0., -1.]])
ORDER = np.array([5, 1, 4, 2, 0, 3])
IDS = dict(zip(CHANNELS, ORDER, strict=True))


def disk(**changes):
    config = dict(names=CHANNELS, actuator_ids=IDS, sites_m=SITES, com_m=CENTER, axes=AXES,
                  density=1000., diameter_m=.076, horizontal_gain=.5, vertical_gain=1.)
    return TransverseDiskDrag(**{**config, **changes})


def test_signed_loads_and_permuted_channels():
    model = disk()
    rng = np.random.default_rng(6027)
    for _ in range(50):
        nu, thrust = rng.normal(size=(2, 6))
        forces = []
        for i, (site, axis) in enumerate(zip(SITES, AXES, strict=True)):
            relative = nu[:3] + np.cross(nu[3:], site-CENTER)
            normal = relative - axis*(axis @ relative)
            flux = np.sqrt(.5*1000.*np.pi*.038**2*abs(thrust[ORDER[i]]))
            forces.append(-flux * normal * (.5 if i < 4 else 1.))
        expected = np.r_[np.sum(forces, axis=0), np.cross(SITES-CENTER, forces).sum(axis=0)]
        got = model.wrench(nu, thrust)
        np.testing.assert_allclose(got, expected, atol=1.e-12)
        np.testing.assert_allclose(model.wrench(nu, -thrust), got, atol=1.e-12)
        assert got @ nu <= 1.e-12


def test_axial_motion_and_rotation():
    model = disk()
    for i, axis in enumerate(AXES):
        u = np.eye(6)[ORDER[i]]
        np.testing.assert_allclose(model.wrench(np.r_[axis, 0., 0., 0.], u), 0., atol=1.e-12)
    nu = np.array([1., 0., 0., 0., 0., 0.])
    f = model.wrench(nu, np.eye(6)[ORDER[4]])
    assert f[4] < 0 and f[0] < 0
    assert f[4] == pytest.approx(.0565*f[0])
    np.testing.assert_allclose(model.wrench(nu, np.zeros(6)), 0.)
    assert model.wrench(np.eye(6)[4], np.ones(6))[4] < 0


@pytest.mark.parametrize('wet,enabled', [(0., True), (.4, True), (1., True), (1., False)])
def test_runtime_rotates_and_scales_once(wet, enabled):
    rot = np.array([[0., 0., -1.], [0., 1., 0.], [1., 0., 0.]])
    ctrl = np.arange(6, dtype=float)
    nu = np.array([.7, .4, .15, .5, -.3, .6])
    data = SimpleNamespace(xfrc_applied=np.ones((2, 6)), ctrl=ctrl.copy())
    keys = ('added_mass_diag', 'linear_damping_diag', 'quadratic_damping_diag')
    hyd = SimpleNamespace(**{k: np.zeros(6) for k in keys}, surface_heave_damping=0.,
                          water_current_world=np.zeros(3), heave_damping_scale=1.)
    rt = SimpleNamespace(data=data, base_id=1, hydrodynamics=hyd)
    if enabled:
        rt.transverse_disk = disk()
    apply_custom_hydrodynamics(
        rt, base_rot=rot, lin_vel_body=nu[:3], rel_lin_vel_world=rot @ nu[:3],
        nu_rel_body=nu, rel_acc_body=np.zeros(6), submerged=wet,
        coefficient_scales=SimpleNamespace(**{k: np.ones(6) for k in keys}),
    )
    load = disk().wrench(nu, ctrl) if enabled else np.zeros(6)
    np.testing.assert_allclose(data.xfrc_applied[1], 1. + wet*np.r_[rot @ load[:3], rot @ load[3:]])
    np.testing.assert_array_equal(data.xfrc_applied[0], 1.)
    np.testing.assert_array_equal(data.ctrl, ctrl)


@pytest.mark.parametrize('change', [
    dict(axes=AXES*2), dict(sites_m=SITES[:5]), dict(names=CHANNELS[::-1]),
    dict(actuator_ids={**IDS, CHANNELS[3]: 1}), dict(actuator_ids={**IDS, CHANNELS[2]: 4.}),
    dict(density=0.), dict(com_m=CENTER+np.inf), dict(diameter_m=np.nan),
    dict(horizontal_gain=-.1), dict(vertical_gain=np.inf),
])
def test_invalid_setup(change):
    with pytest.raises(ValueError):
        disk(**change)


@pytest.mark.parametrize('bad', [np.zeros(5), np.zeros((6, 1)), np.full(6, np.nan)])
def test_invalid_samples(bad):
    model = disk()
    with pytest.raises(ValueError):
        model.wrench(np.ones(6), bad)
    with pytest.raises(ValueError):
        model.wrench(bad, np.ones(6))
