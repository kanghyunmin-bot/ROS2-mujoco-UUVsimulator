import math

import pytest

from sim.physics.axis_relaxation import AxisRelaxation, heave_resistance_delta


@pytest.mark.parametrize("mass, tau", [(5., .12), (.135, .08)])
def test_relaxation_passivity_and_reset(mass, tau):
    node = AxisRelaxation(mass, tau)
    assert node.step(0., .01, 2., 1.) == 0.
    for i, speed in enumerate((1., -2., -2., 0., .3), 1):
        before = node.energy
        load = node.step(.01 * i, .01, speed, .6)
        assert load * speed * .01 + node.energy - before <= 1e-12
    with pytest.raises(ValueError):
        node.step(.05, .01, 1., 1.)
    assert node.step(.06, .01, 1., 0.) == node.energy == 0.
    assert node.step(.07, .01, 1., 1.) == 0.
    node.reset()
    assert node.step(0., .01, -1., 1.) == 0.


def test_invalid_samples_do_not_advance_state():
    node = AxisRelaxation(1., .1)
    node.step(0., .01, 1., 1.)
    for args in [(.01, 0., 1., 1.), (.01, .01, math.nan, 1.), (.01, .01, 0., 1.5),
                 (.03, .01, 1., 1.)]:
        with pytest.raises(ValueError):
            node.step(*args)
    assert node.step(.01, .01, 0., 1.) > 0.
    for args in [(0., .1), (1., math.inf), (-1., 2.)]:
        with pytest.raises(ValueError):
            AxisRelaxation(*args)


def test_net_heave_load_is_odd_and_passive():
    for i in range(101):
        w = i / 100
        diff = heave_resistance_delta(w, 64., .5)
        assert diff == -heave_resistance_delta(-w, 64., .5)
        assert (diff - 32. * w) * w <= 0.
        assert heave_resistance_delta(w, 64., 0.) == 0.
    assert heave_resistance_delta(.2, 64., 1.) == 0.
    with pytest.raises(ValueError):
        heave_resistance_delta(.1, -1., 1.)
