"""Synthetic coefficients test numerical invariants, never identify vehicle properties."""

import numpy as np
import pytest

from physics.hull import buoyancy_world, diagonal_wrench, inertia_diagnostics
from physics.hydrodynamics_math import added_mass_coriolis


def test_hydrostatic_lever_about_com():
    f, m = buoyancy_world(np.array([1., 2., 3.]), np.array([1.1, 1.8, 3.2]), .01, 1000, 9.81)
    np.testing.assert_allclose(f, [0, 0, 98.1])
    np.testing.assert_allclose(m, [-19.62, -9.81, 0])


def test_diagonal_coriolis_is_power_neutral_and_drag_passive():
    nu = np.array([1., -2., 3., -.5, -.2, .1])
    mass = np.arange(1., 7.)
    z = np.zeros(6)
    assert nu @ diagonal_wrench(nu, z, z, z, mass) == pytest.approx(0, abs=1e-12)
    assert nu @ diagonal_wrench(nu, z, mass, mass, mass) < 0
    np.testing.assert_allclose(diagonal_wrench(z, nu, z, z, mass), -mass * nu)
    a = np.diag(mass) + .1 * np.ones((6, 6))
    c = added_mass_coriolis(a, nu)
    np.testing.assert_allclose(c + c.T, 0., atol=1e-13)
    assert nu @ c @ nu == pytest.approx(0, abs=1e-12)


def test_delayed_added_mass_converges_only_in_stable_regime():
    m = np.array([10., 10., 10., 1., 2., 3.])
    a = .4 * m
    eff, radius = inertia_diagnostics(m, a)
    assert radius == pytest.approx(.4)
    force = np.array([5., 0., 0., 0., 0., 0.])
    exact = np.linalg.solve(eff, force)[0]
    errors = []
    for steps in (500, 1000, 2000):
        speed = accel = 0.
        for _ in range(steps):
            accel = (force[0] - a[0] * accel) / m[0]
            speed += accel / steps
        errors.append(abs(speed - exact))
    np.testing.assert_allclose(np.array(errors[:-1]) / errors[1:], 2., rtol=1e-7)
    assert inertia_diagnostics(m, m * 1.1)[1] > 1.
    coupled = np.diag(a)
    coupled[0, 4] = coupled[4, 0] = .1
    assert inertia_diagnostics(m, coupled)[1] < 1.
    with pytest.raises(ValueError):
        inertia_diagnostics(m, -a)
    with pytest.raises(ValueError):
        inertia_diagnostics(np.zeros(6), a)
