"""Energy, current-relative velocity and compatibility at the CPU transfer hook."""
from dataclasses import FrozenInstanceError

import numpy as np
import pytest

from sim.physics.experimental_loads import transfer_wrench
from sim.physics.passive_body import Exchange, PassiveBodyResistance


def body(**kwargs):
    args = dict(linear=np.diag([2., 4., 6., 1., 1., 3.]),
                quadratic=np.array([1., .2, 0., 0., 0., .2]))
    return PassiveBodyResistance(**(args | kwargs))


def test_pair_uses_signed_or_absolute_speed_and_reacts_on_both_axes():
    v = np.array([-2., 0., 0., 0., 3., 0.])
    baseline = body().wrench(v)
    for absolute, expected in [(False, [24., 0., 0., 0., 16., 0.]),
                               (True, [-24., 0., 0., 0., -16., 0.])]:
        pair = Exchange(0, 4, 0, 4., absolute)
        delta = transfer_wrench(v, body(exchanges=(pair,))) - baseline
        np.testing.assert_allclose(delta, expected)
        assert v @ delta == 0.
        assert v[4] * delta[4] != 0.  # Omitting the force reaction adds or removes power.


def test_matrix_and_paired_power_against_independent_formula():
    rng = np.random.default_rng(128)
    b = rng.normal(size=(6, 6))
    linear = b.T @ b + np.eye(6)
    square = np.arange(6) / 10.
    terms = [Exchange(0, 2, 0, 1.2, True), Exchange(1, 5, 0, -.7, False)]
    f = body(linear=linear, quadratic=square, exchanges=terms,
             yaw_boost=2., yaw_transition=.3)
    for v in rng.normal(size=(70, 6)):
        force = transfer_wrench(v, f)
        dissipated = v @ linear @ v + np.sum(square * abs(v)**3)
        dissipated += 2. * v[5]**2 / (1. + (v[5] / .3)**2)
        assert force @ v == pytest.approx(-dissipated, abs=1.e-11)
        assert force @ v <= 0.
    saved = f.wrench(v)
    linear[:] = -1.
    square[:] = -1.
    terms.clear()
    np.testing.assert_array_equal(saved, f.wrench(v))
    np.testing.assert_array_equal(f.wrench(np.zeros(6)), np.zeros(6))
    with pytest.raises((FrozenInstanceError, AttributeError)):
        f.yaw_boost = -1.
    with pytest.raises(ValueError):
        f.linear[0, 0] = -1.
    with pytest.raises(ValueError):
        f.quadratic.setflags(write=True)


def test_legacy_pair_and_pure_skew_path_are_equivalent():
    pairs = [Exchange(1, 5, 0, 2., False), Exchange(2, 4, 0, -3., False)]
    alternative = body(linear=np.zeros((6, 6)), quadratic=np.zeros(6), exchanges=pairs)
    for v in np.random.default_rng(10).normal(size=(7, 6)):
        np.testing.assert_allclose(transfer_wrench(v, (2., -3.)), alternative.wrench(v),
                                   rtol=0., atol=1.e-14)


def test_shaft_only_resistance_and_rate_reversal():
    f = body(yaw_boost=4., yaw_transition=.25)
    rates = np.linspace(-2., 2., 33)
    moments = [f.wrench([0., 0., 0., 0., 0., v])[5] for v in rates]
    assert np.all(np.diff(moments) < 0.)
    np.testing.assert_allclose(moments, -np.array(moments[::-1]))


@pytest.mark.parametrize('values', [
    dict(linear=np.eye(5)),
    dict(linear=np.eye(6) - .4 * np.ones((6, 6))),
    dict(linear=np.eye(6) + np.eye(6, k=1)),
    dict(linear=np.full((6, 6), np.nan)),
    dict(quadratic=np.full(6, -.01)), dict(quadratic=np.full(6, np.inf)),
    dict(quadratic=np.ones((6, 1))), dict(yaw_boost=-.01), dict(yaw_boost=25.),
    dict(yaw_transition=0.), dict(exchanges=[None]),
])
def test_invalid_resistance(values):
    with pytest.raises(ValueError):
        body(**values)


@pytest.mark.parametrize('pair', [
    (-1, 2, 3, 1., True), (0, 0, 1, .1, False), (0, 1, 6, -1., False),
    (2, 3, 0, np.inf, True), (1, 2, 0, 1., 'yes'), (True, 1, 2, 1., True),
])
def test_invalid_exchange(pair):
    with pytest.raises(ValueError):
        Exchange(*pair)


def test_reject_bad_velocities_and_overflow():
    model = body()
    for v in (np.zeros(5), np.zeros((2, 3)), np.full(6, np.inf), np.full(6, np.nan),
              np.full(6, 1.e200)):
        with pytest.raises(ValueError):
            transfer_wrench(v, model)


def test_no_silent_complex_to_real_projection():
    with pytest.raises(ValueError):
        body(linear=np.eye(6, dtype=complex) * (1. + .4j))
    with pytest.raises(ValueError):
        body().wrench(np.full(6, 1.j))


def test_exact_nullspace_and_very_small_negative_modes():
    rank_one = np.ones((6, 6))
    f = body(linear=rank_one, quadratic=np.zeros(6))
    v = np.array([1., -1., 2., -2., 0., 0.])
    np.testing.assert_array_equal(f.wrench(v), np.zeros(6))
    deficit = rank_one.copy()
    deficit[-1, -1] = np.nextafter(1., 0.)
    with pytest.raises(ValueError):
        body(linear=deficit)
    off_diagonal = np.zeros((6, 6))
    off_diagonal[0, 1] = off_diagonal[1, 0] = 1.e-25
    with pytest.raises(ValueError):
        body(linear=off_diagonal)
    singular = np.diag([0., 0., 1.e-30, 0., 1., 0.])
    body(linear=singular)
    singular[2, 2] *= -1.
    with pytest.raises(ValueError):
        body(linear=singular)


@pytest.mark.parametrize("bad", [
    np.complex128(1. + .4j), np.complex64(1.j), 1. + 0.j, np.array([.1]), True, "0.1"
])
def test_scalars_must_be_real_numbers(bad):
    with pytest.raises(ValueError):
        Exchange(0, 1, 2, bad, False)
    with pytest.raises(ValueError):
        body(yaw_boost=bad)
    with pytest.raises(ValueError):
        body(yaw_transition=bad)


def test_reject_arrays_hiding_complex_objects():
    v = np.array([np.complex128(1. + .1j)] * 6, dtype=object)
    with pytest.raises(ValueError):
        body(quadratic=v)
    with pytest.raises(ValueError):
        body().wrench(v)
