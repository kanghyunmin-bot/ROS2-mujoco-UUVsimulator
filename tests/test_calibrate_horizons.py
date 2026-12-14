"""Contracts for the offline calibration split, axis replacement and selection."""
import importlib.util
from pathlib import Path
import numpy as np
import pytest

spec = importlib.util.spec_from_file_location(
    "calibrate_horizons", Path(__file__).resolve().parents[1] / "tools/calibrate_horizons.py")
cal = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cal)


def test_split_prevents_regression_fitting():
    cal.validate_split(cal.TRAINING, "training")
    with pytest.raises(ValueError):
        cal.validate_split(["7m"], "training")
    with pytest.raises(ValueError):
        cal.validate_split(["random"], "regression")
    with pytest.raises(ValueError):
        cal.validate_split(["random", "random"], "training")


def test_axis_changes_only_the_selected_translation_coefficient():
    profiles = cal.candidates()
    for axis, name in enumerate(("x", "y", "z")):
        for key in ("linear_damping_linear", "quadratic_damping_linear"):
            for index in range(3):
                expected = profiles["cfd" if index == axis else "standard"][key][index]
                assert profiles["cfd_" + name][key][index] == expected
        for key in profiles["standard"]:
            if key not in ("linear_damping_linear", "quadratic_damping_linear"):
                assert profiles["cfd_" + name][key] == profiles["standard"][key]


def test_horizon_rmse_keeps_cumulative_samples_and_removes_initial_offset():
    t = np.arange(.1, 10.01, .1)
    pressure = np.column_stack((t, 100 + t * cal.replay.RHO * cal.replay.G))
    rates = np.column_stack((t, np.ones((len(t), 3))))
    metrics = cal.horizon_metrics(pressure, rates)
    assert metrics["1"]["relative_depth_m"]["n"] == 10
    assert metrics["10"]["rates_rad_s"]["n"] == 100
    assert metrics["1"]["relative_depth_m"]["rmse"][0] == pytest.approx(
        np.sqrt(np.mean(np.arange(0., 1., .1)**2)))


def test_selection_rejects_fast_mean_with_slow_tail_and_fails_closed():
    scores = {
        "accurate_slow": {"objective": .1, "cost": {"p99_ms": .8, "over_budget_fraction": .1}},
        "feasible": {"objective": 1., "cost": {"p99_ms": .4, "over_budget_fraction": .005}},
    }
    assert cal.select_model(scores, .5, .01) == "feasible"
    assert cal.select_model(scores, .2, .01) is None


def test_aggregate_pools_by_sample_count():
    def row(n, depth):
        metrics = {
            str(h): {
                "relative_depth_m": {"n": n, "rmse": [depth]},
                "pressure_pa": {"n": n, "rmse": [depth * 100]},
                "rates_rad_s": {"n": n, "rmse": [0., 0., 0.]},
            } for h in cal.HORIZONS
        }
        # Horizon keys are integer seconds in the persisted contract.
        metrics = {str(int(float(k))): v for k, v in metrics.items()}
        return {"horizons": metrics, "contact_steps": 1, "step_cost_ms": [.2, .3]}
    pooled = cal.aggregate([row(1, 1.), row(3, 3.)])
    assert pooled["horizons"]["10"]["relative_depth_m"]["rmse"] == pytest.approx([np.sqrt(7.)])
    assert pooled["objective"] == pytest.approx(14.)
    assert pooled["contact_steps"] == 2
    assert pooled["cost"]["samples"] == 4


def test_unknown_split_is_rejected():
    with pytest.raises(ValueError, match="Unknown data split"):
        cal.validate_split(["7m"], "validation")


def test_duplicate_pwm_cannot_cross_training_regression_boundary():
    with pytest.raises(ValueError, match="across splits"):
        cal.validate_sources({
            "random": {"trial": "random", "source_sha256": {"rc-out": "same"}},
            "7m": {"trial": "7m", "source_sha256": {"rc-out": "same"}},
        })
    with pytest.raises(ValueError, match="trial mismatch"):
        cal.validate_sources({"random": {"trial": "7m", "source_sha256": {"rc-out": "unique"}}})


def test_budget_fraction_is_strict_and_has_fixed_half_ms_reference():
    scores = {"boundary": {"objective": 0., "cost": {"p99_ms": .4, "over_budget_fraction": .01}}}
    assert cal.select_model(scores, .5, .01) is None
    assert cal.select_model(scores, 1., .02) == "boundary"


@pytest.mark.parametrize("p99,fraction", [(float("nan"), .01), (0., .01), (.5, -1.), (.5, float("inf")), (.5, 1.1)])
def test_invalid_cost_limits_rejected(p99, fraction):
    with pytest.raises(ValueError):
        cal.select_model({}, p99, fraction)
