"""Compare the offline signed-thrust wrench with the actual Standard actuator dispatch."""
from types import SimpleNamespace

import numpy as np
import pytest

from physics.thruster_mapping import BLUEROV2_PROP_SPIN_SIGNS, BLUEROV2_SERVO_MAP
from sim.physics.standard_wrench import standard_wrench_basis
from sim.runtime.thruster_actuator_wrench import accumulate_thruster_wrench


NAMES = BLUEROV2_SERVO_MAP
SPIN = dict(zip(NAMES, BLUEROV2_PROP_SPIN_SIGNS, strict=True))
SCALES = dict(zip(NAMES[:4], (.6, .8, .65, .7), strict=True))
C = np.array([0., 0., .011])
POS = np.array([[.1355, -.1, 0.], [.1355, .1, 0.], [-.1475, -.1, 0.],
                [-.1475, .1, 0.], [.0025, -.1105, .0675], [.0025, .1105, .0675]])
D = 2.**-.5
AXES = np.array([[-D, -D, 0.], [-D, D, 0.], [D, -D, 0.], [D, D, 0.],
                 [0., 0., -1.], [0., 0., -1.]])


def basis(**overrides):
    kw = dict(names=NAMES, sites=POS, axes=AXES, com=C, spins=SPIN,
              yaw_scales=SCALES, reaction_gain_m=.01)
    return standard_wrench_basis(**{**kw, **overrides})


@pytest.mark.parametrize('gain', [0., .01])
@pytest.mark.parametrize('sign', [-1., 0., 1.])
def test_offline_wrench_matches_runtime(gain, sign):
    mounts = {key: (1, AXES[i], np.cross(POS[i]-C, AXES[i])) for i, key in enumerate(NAMES)}
    a = basis(reaction_gain_m=gain)
    for n, values in enumerate([*np.eye(6), [2., -3., 7., 4., -1., 6.]]):
        rt = SimpleNamespace(
            yaw_torque_thruster_scales=SCALES, yaw_torque_scale=1., yaw_thrusters=NAMES[:4],
            prop_spin_sign=SPIN, last_force_body=np.zeros(3), last_torque_body=np.zeros(3),
            last_reaction_torque_body=np.zeros(3), last_reaction_torque_world=np.zeros(3),
            _fixed_mounts=mounts)
        f = np.asarray(values)*sign
        for j, name in enumerate(NAMES):
            accumulate_thruster_wrench(rt, name=name, aid=j, sid=j, force=f[j], base_id=1,
                                       base_rot=np.eye(3), com_body=C, reaction_torque_gain=gain)
        want = np.r_[rt.last_force_body, rt.last_torque_body+rt.last_reaction_torque_body]
        np.testing.assert_allclose(f@a, want, atol=1.e-13)


def test_vertical_pair_and_horizontal_side_effects():
    delta = basis() - basis(reaction_gain_m=0.)
    assert delta[4, 5] == pytest.approx(.01)
    assert delta[5, 5] == pytest.approx(-.01)
    assert np.all(delta[:4, 5] == 0.)
    assert np.all(delta[:4, 3:5] != 0.)
    np.testing.assert_allclose(delta[:, :3], 0.)
    assert basis(spins={**SPIN, 'ver_rf': -1})[4, 5] == pytest.approx(-.01)
    shifted = np.array([.15, -.21, -.03])
    np.testing.assert_allclose(basis(com=C+shifted, sites=POS+shifted), basis(), atol=1.e-14)


@pytest.mark.parametrize('invalid', [
    dict(names=NAMES[::-1]), dict(spins={}), dict(spins={**SPIN, 'ver_lf': 0}),
    dict(yaw_scales={**SCALES, 'ver_lf': .8}), dict(sites=POS[:4]),
    dict(com=[np.nan, 0., 0.]), dict(axes=AXES*2.), dict(axes=AXES[:3]),
    dict(reaction_gain_m=-1.), dict(reaction_gain_m=np.inf),
    dict(yaw_scales={**SCALES, 'yaw_rf': np.nan}),
])
def test_bad_assembly_rejected(invalid):
    with pytest.raises(ValueError):
        basis(**invalid)
