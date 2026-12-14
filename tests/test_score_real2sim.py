"""Enforce training-only selection and source-disjoint archived scoring."""
import copy
import json

import pytest

from tools.score_real2sim import HORIZONS, REGRESSION, SCALES, TRAINING, choose, evaluate, freeze, score_windows


def synthetic():
    def source(name):
        return {"source": {"trial": name, "source_sha256": {"rc-out": "digest-" + name}}}

    def windows(trials, error):
        summary = {"relative_depth_m": {"n": 10, "rmse": [error]},
                   "rates_rad_s": {"n": 50, "rmse": [error, error, error]}}
        return [{"trial": trial, "start_s": 1., "contact_steps": 0,
                 "horizons": {str(h): copy.deepcopy(summary) for h in HORIZONS}} for trial in sorted(trials)]

    data = {"training_trials": sorted(TRAINING), "regression_trials": sorted(REGRESSION),
            "objective_scales": SCALES, "horizons_s": list(HORIZONS), "regression_independent": False,
            "engine": "mujoco", "config_sha256": "config", "profile_sha256": {"a": "hash-a", "b": "hash-b"},
            "training": {"sources": {t: source(t) for t in TRAINING},
                         "windows": {"a": windows(TRAINING, .1), "b": windows(TRAINING, .2)}}}
    regression = {"sources": {t: source(t) for t in REGRESSION},
                  "windows": {"a": windows(REGRESSION, 2.), "b": windows(REGRESSION, .01)}}
    return data, regression


def test_weighted_objective_from_synthetic_residuals():
    data, _ = synthetic()
    score = score_windows(data["training"]["windows"]["a"], TRAINING)
    assert score["objective"] == pytest.approx(((.1 / .5) ** 2 + (.1 / .2) ** 2) / 2)


def test_regression_cannot_select_or_change_frozen_winner(tmp_path):
    training, regression = synthetic()
    assert choose(training)[0] == "a"
    leaked = {**training, "regression": regression}
    with pytest.raises(ValueError, match="must not contain regression"):
        choose(leaked)
    input_path = tmp_path / "training.json"
    input_path.write_text(json.dumps(training))
    frozen = freeze(input_path, tmp_path / "selection")
    results_path = tmp_path / "results.json"
    results_path.write_text(json.dumps(leaked))
    report = evaluate(tmp_path / "selection/freeze.json", results_path, tmp_path / "evaluation", "b")
    assert report["selected"] == frozen["selected"] == "a"
    assert report["scores"]["a"]["objective"] > report["scores"]["b"]["objective"]
    assert not report["regression_independent"]
    assert (tmp_path / "evaluation/windows.csv").exists()
    assert "<polyline" in (tmp_path / "evaluation/depth.svg").read_text()


def test_rejects_duplicate_sources_and_changed_freeze(tmp_path):
    training, regression = synthetic()
    training_path = tmp_path / "training.json"
    training_path.write_text(json.dumps(training))
    freeze(training_path, tmp_path / "selection")
    results = {**training, "regression": regression}
    first_regression = next(iter(REGRESSION))
    first_training = next(iter(TRAINING))
    results["regression"]["sources"][first_regression]["source"]["source_sha256"]["rc-out"] = (
        results["training"]["sources"][first_training]["source"]["source_sha256"]["rc-out"])
    result_path = tmp_path / "results.json"
    result_path.write_text(json.dumps(results))
    with pytest.raises(ValueError, match="leakage"):
        evaluate(tmp_path / "selection/freeze.json", result_path, tmp_path / "out")
    results["training"]["windows"]["a"][0]["start_s"] = 3.
    result_path.write_text(json.dumps(results))
    with pytest.raises(ValueError, match="provenance"):
        evaluate(tmp_path / "selection/freeze.json", result_path, tmp_path / "out2")


def test_rejects_different_candidate_windows():
    training, _ = synthetic()
    training["training"]["windows"]["a"][0]["start_s"] = 2.
    with pytest.raises(ValueError, match="different trial windows"):
        choose(training)
