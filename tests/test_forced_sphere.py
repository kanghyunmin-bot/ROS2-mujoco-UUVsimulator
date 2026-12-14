"""Synthetic potential-flow checks, never measured vehicle coefficients."""

import json
import math

import numpy as np
import pytest

from tools.check_forced_sphere import generate, motion, phase_check, sphere_added_mass
from tools.identify_forced_motion import fit, load


def test_ideal_sphere_recovers_inertia_on_distinct_withheld_motion():
    mass = sphere_added_mass(.1, 1000.)
    assert mass == pytest.approx(2 * math.pi / 3)
    result = fit(motion(.01, mass), motion(.01, mass, validation=True))
    assert result["added_inertia"] == pytest.approx(mass, rel=1e-12)
    assert result["linear_damping"] == pytest.approx(0., abs=1e-12)
    assert result["quadratic_damping"] == pytest.approx(0., abs=1e-12)
    assert result["validation"]["rmse"] < 1e-12
    assert not result["deployment_qualified"]


def test_phase_and_sampling_bias_are_observable():
    mass = sphere_added_mass(.1, 1000.)
    phase = phase_check(mass)
    assert phase["force_phase_relative_velocity_rad"] == pytest.approx(-math.pi / 2, abs=1e-12)
    assert phase["force_amplitude_n"] == pytest.approx(mass * .2 * 1.7)
    coarse = fit(motion(.2, mass, differentiated=True), motion(.2, mass, validation=True, differentiated=True))
    fine = fit(motion(.01, mass, differentiated=True), motion(.01, mass, validation=True, differentiated=True))
    assert abs(coarse["added_inertia"] / mass - 1.) > abs(fine["added_inertia"] / mass - 1.)
    assert coarse["validation"]["rmse"] > fine["validation"]["rmse"]


def test_rank_deficiency_and_input_validation():
    train = motion(.01, 2.)
    train[:, 2] = train[:, 1]
    with pytest.raises(ValueError, match="distinguish"):
        fit(train, motion(.01, 2., validation=True))
    for value in (0., -1., np.nan, np.inf):
        with pytest.raises(ValueError):
            sphere_added_mass(value, 1000.)
    with pytest.raises(ValueError, match="divide"):
        motion(.07, 2.)


def test_generated_csv_is_consumable_and_output_is_not_overwritten(tmp_path):
    output = tmp_path / "sphere"
    report = generate(output)
    assert json.loads((output / "results.json").read_text()) == report
    assert len(load(output / "training.csv")) == 1201
    assert len(load(output / "validation.csv")) == 1201
    assert len((output / "sampling.csv").read_text().splitlines()) == 6
    assert "distinguish" in report["rank_deficient_case_rejected"]
    with pytest.raises(FileExistsError):
        generate(output)
