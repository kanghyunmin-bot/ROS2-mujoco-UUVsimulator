"""Passivity, continuity and invalid inputs for the optional yaw resistance."""

import math
import numpy as np
import pytest
from uuv_mujoco.sim.physics.turn_resistance import TurnResistance


def test_passivity_and_monotonicity():
    rates = np.linspace(-8., 8., 16001)
    for boost in (0., 4., 8.):
        law = TurnResistance(1., boost, .28, 0.)
        torque = np.array([-w * law.coefficient(w) for w in rates])
        assert np.all(torque * rates <= 0.)
        assert np.all(np.diff(torque) <= 0.)
        np.testing.assert_allclose(torque, -torque[::-1], atol=1.e-12)
    law = TurnResistance(2., 4., .4, 1.)
    assert law.coefficient(0.) == 6.
    assert law.coefficient(.4) == pytest.approx(4.4)
    assert law.coefficient(-.4) == law.coefficient(.4)


def test_reject_invalid_resistance():
    for bad in [(1., 8.1, .3, 1.), (1., 2., 0., 1.), (1., 1., .3, -.1),
                (math.nan, 1., .3, 1.), (1., math.inf, .3, 1.)]:
        with pytest.raises(ValueError):
            TurnResistance(*bad)
    for speed in (math.inf, -math.inf, math.nan):
        with pytest.raises(ValueError):
            TurnResistance(1., 1., .3, 1.).coefficient(speed)
