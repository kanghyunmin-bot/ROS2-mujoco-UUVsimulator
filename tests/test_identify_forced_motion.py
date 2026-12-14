"""Analytic synthetic signals only. These numbers are not vehicle coefficients."""
import numpy as np
import pytest

from tools.identify_forced_motion import fit


def excitation(omega, mass=.7):
    t = np.linspace(0., 8*np.pi / omega, 801)
    v = .6*np.sin(omega*t)
    a = .6*omega*np.cos(omega*t)
    return np.column_stack((t, v, a, .01 - mass*a - .9*v - 3.5*np.abs(v)*v))


def test_recover_passive_terms_from_two_excitations():
    training = excitation(1.8)
    test = excitation(2.5)
    test[:, 3] += .02
    result = fit(training, test)
    assert result["added_inertia"] == pytest.approx(.7)
    assert result["linear_damping"] == pytest.approx(.9)
    assert result["quadratic_damping"] == pytest.approx(3.5)
    assert result["constant_load"] == pytest.approx(.01)
    assert result["training"]["rmse"] < 1.e-12
    assert result["validation"]["rmse"] == pytest.approx(.02)
    assert result["coefficients_nonnegative"]
    assert not result["deployment_qualified"]
    assert not fit(excitation(1.8, -.4), test)["coefficients_nonnegative"]


def test_steady_collinear_and_duplicated_records_cannot_identify_terms():
    a, b = excitation(1.), excitation(2.)
    with pytest.raises(ValueError, match="different excitation"):
        fit(a, a.copy())
    a[:, 2] = a[:, 1]
    with pytest.raises(ValueError, match="distinguish"):
        fit(a, b)
    a[:, 2] = 0.
    with pytest.raises(ValueError, match="both signs"):
        fit(a, b)
    b[0, 3] = np.nan
    with pytest.raises(ValueError, match="finite"):
        fit(b, a)
