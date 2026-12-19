"""Frame and failure boundaries of optional differential yaw calibration."""
import numpy as np
import pytest
from types import SimpleNamespace
from uuv_mujoco.sim.physics.paired_yaw import paired_yaw_scales
from sim.runtime.thruster_actuator_wrench import accumulate_thruster_wrench


def setup_pair():
    names = ('yaw_rf', 'yaw_lf', 'yaw_rr', 'yaw_lr')
    gains = dict(zip(names, (1.2, .8, 1., 1.)))
    return names, gains


def test_pair_neutral_and_differential():
    names, gains = setup_pair()
    assert set(paired_yaw_scales(gains, .5, 0.).values()) == {.5}
    scales = paired_yaw_scales(gains, .5, 1.)
    assert scales[names[0]] * 1.2 == pytest.approx(.5)
    assert scales[names[1]] * .8 == pytest.approx(.5)
    for different in (False, True):
        state = SimpleNamespace(
            yaw_torque_thruster_scales=scales, yaw_torque_scale=.4, yaw_thrusters=names,
            last_force_body=np.zeros(3), last_torque_body=np.zeros(3),
            last_reaction_torque_body=np.zeros(3), last_reaction_torque_world=np.zeros(3),
            _fixed_mounts={n: (1, np.array([1., 0., 0.]), np.array([0., 0., (-1.)**j]))
                           for j, n in enumerate(names)})
        for j, name in enumerate(names):
            accumulate_thruster_wrench(
                state, name=name, aid=j, sid=j, force=gains[name]*((-1.)**j if different else 1.),
                base_id=1, base_rot=np.eye(3), com_body=np.zeros(3), reaction_torque_gain=0.)
        torque = state.last_torque_body + state.last_reaction_torque_body
        assert torque[2] == pytest.approx(2. if different else 0., abs=1.e-12)
        assert state.last_force_body[0] == pytest.approx(.4 if different else 4.)


def test_invalid_calibration():
    names, gains = setup_pair()
    for s, b in [(-.5, .5), (.4, np.nan), (.4, 2.), (0., .2)]:
        with pytest.raises(ValueError):
            paired_yaw_scales(gains, s, b)
    for bad in [{}, dict(gains, yaw_rf=0), dict(gains, yaw_lr=np.inf)]:
        with pytest.raises(ValueError):
            paired_yaw_scales(bad, .5, .5)
