"""Verify training-only cost gating and reproducible frontier provenance."""
import copy
import json

import numpy as np
import pytest

from tools.calibration_frontier import build_rows, generate
from tools.score_real2sim import HORIZONS, REGRESSION, SCALES, TRAINING, score_windows


def sample_data():
    data = {"training_trials": sorted(TRAINING), "regression_trials": sorted(REGRESSION),
            "objective_scales": SCALES, "horizons_s": list(HORIZONS), "regression_independent": False,
            "engine": "newton-mujoco", "timing_scope": "offline run_step",
            "versions": {"mujoco": "4.1.0", "newton": "1.9.0", "warp-lang": "1.20.1"},
            "config_sha256": "config", "profile_sha256": {"a": "profile-a", "b": "profile-b"},
            "training": {"sources": {}, "windows": {}, "pooled": {}}}
    for trial in TRAINING:
        data["training"]["sources"][trial] = {"source": {"trial": trial, "source_sha256": {"rc-out": trial}}}
    for name, error, cost in (("a", .1, [.5] * 100), ("b", .2, [.2] * 99 + [.6])):
        metric = {"relative_depth_m": {"n": 10, "rmse": [error]},
                  "rates_rad_s": {"n": 20, "rmse": [error] * 3}}
        windows = [{"trial": trial, "start_s": 1., "timestep_s": .001,
                    "horizons": {str(h): copy.deepcopy(metric) for h in HORIZONS},
                    "step_cost_ms": cost[:]} for trial in sorted(TRAINING)]
        values = cost * len(TRAINING)
        data["training"]["windows"][name] = windows
        data["training"]["pooled"][name] = {
            "objective": score_windows(windows, TRAINING)["objective"],
            "cost": {"samples": len(values), "p50_ms": float(np.percentile(values, 50)),
                     "p99_ms": float(np.percentile(values, 99)),
                     "over_budget_fraction": sum(v > .5 for v in values) / len(values)}}
    return data


def test_budget_boundary_and_two_axis_frontier():
    rows = {r["candidate"]: r for r in build_rows(sample_data())}
    assert rows["a"]["p99_ms"] == .5 and rows["a"]["budget_pass"]
    assert rows["b"]["over_0_5ms_fraction"] == .01 and not rows["b"]["budget_pass"]
    assert rows["a"]["frontier"] and rows["b"]["frontier"]
    assert rows["a"]["feasible_frontier"] and not rows["b"]["feasible_frontier"]


def test_rejects_regression_leak_missing_cost_and_unmatched_time_step():
    data = sample_data()
    with pytest.raises(ValueError, match="must not contain regression"):
        build_rows({**data, "regression": {}})
    missing = copy.deepcopy(data)
    del missing["training"]["windows"]["a"][0]["step_cost_ms"]
    with pytest.raises(ValueError, match="Missing per-step"):
        build_rows(missing)
    changed = copy.deepcopy(data)
    changed["training"]["windows"]["b"][0]["timestep_s"] = .002
    with pytest.raises(ValueError, match="time steps"):
        build_rows(changed)


def test_provenance_and_svg_axes(tmp_path):
    training = sample_data()
    input_path = tmp_path / "training.json"
    input_path.write_text(json.dumps(training))
    implementation = {"git_head": "source-revision", "git_status": " M measurement.py"}
    implementation_path = tmp_path / "implementation.json"
    implementation_path.write_text(json.dumps(implementation))
    report = generate(input_path, tmp_path / "out")
    assert report["selected_feasible"] == "a"
    assert report["implementation"] == implementation
    assert report["versions"]["newton"] == "1.9.0"
    assert len(report["source_sha256"]) == len(report["implementation_sha256"]) == 64
    svg = (tmp_path / "out/frontier.svg").read_text()
    assert "P99 run_step computation [ms]" in svg
    assert "Normalized training objective" in svg
    assert "both budget conditions pass" in svg
    assert (tmp_path / "out/frontier.csv").exists()
    with pytest.raises(FileExistsError):
        generate(input_path, tmp_path / "out")


def test_missing_version_or_pooled_mismatch_fails_closed():
    data = sample_data()
    del data["versions"]["newton"]
    with pytest.raises(ValueError, match="software versions"):
        build_rows(data)
    data = sample_data()
    data["training"]["pooled"]["a"]["cost"]["p99_ms"] = .1
    with pytest.raises(ValueError, match="disagree"):
        build_rows(data)
