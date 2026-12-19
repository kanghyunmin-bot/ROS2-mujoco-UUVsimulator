import math

import pytest

from sim.physics.surge_lift import surge_lift


def test_zero_work_and_partial_immersion():
    for u in (-.8, 0., .8):
        for w in (-.2, 0., .2):
            x, z = surge_lift(u, w, 9., .5)
            assert x*u + z*w == pytest.approx(0.)
            assert (x*2, z*2) == surge_lift(u, w, 9., 1.)
            assert surge_lift(u, w, 9., 0.) == (0., 0.)
    assert surge_lift(1., 0., 9., 1.) == (0., -9.)


def test_invalid_state():
    for x in ((0., 1., math.nan, 0.), (.1, 1., 0., -1.), (math.inf, 0., 1., 1.)):
        with pytest.raises(ValueError):
            surge_lift(*x)
