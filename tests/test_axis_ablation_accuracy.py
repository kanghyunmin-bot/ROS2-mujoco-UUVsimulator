"""Independent feature ablations retain existing coefficient provenance."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

spec = importlib.util.spec_from_file_location(
    "axis_ablation_accuracy", Path(__file__).resolve().parents[1] / "tools/axis_ablation_accuracy.py")
ablation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ablation)


def test_one_factor_damping_ablation_does_not_invent_added_mass():
    standard = ablation.cal.candidates()["standard"]
    profiles = ablation.build_candidates(standard, standard, ["sealed_fixture"])
    reduced = profiles["translation_damping_only"]
    assert reduced["linear_damping_angular"] == [0., 0., 0.]
    assert reduced["quadratic_damping_angular"] == [0., 0., 0.]
    assert reduced["quadratic_damping_linear"] == standard["quadratic_damping_linear"]
    assert reduced["added_mass_linear"] == standard["added_mass_linear"]
    assert profiles["inflow_prior"]["thruster_inflow"]["calibration_status"] == "uncalibrated_prior"
    assert profiles["sealed_displacement"]["displacement_geoms"] == ["sealed_fixture"]
    assert "thruster_inflow" not in standard


def test_instant_motor_preserves_signed_target_without_invented_tau():
    assert ablation.instant_response(100., -200., .001, .04, .06) == -200.


@pytest.mark.parametrize("measure_cost", [False, True])
def test_instant_override_and_profile_apply_in_both_modes(tmp_path, monkeypatch, measure_cost):
    import physics.t200 as t200
    original_response = t200.thruster_response
    seen = []
    profile = tmp_path / "candidate.json"
    folder = tmp_path / "window"
    folder.mkdir()
    marker = {"timestep_s": .001, "horizons": {"measured": True}}

    def runtime(args):
        seen.append(args.profile_file)

    monkeypatch.setattr(ablation.cal.replay, "create_runtime", runtime)

    def invoke(*args):
        assert t200.thruster_response is ablation.instant_response
        ablation.cal.replay.create_runtime(SimpleNamespace(profile_file="unselected"))
        return marker.copy()

    if measure_cost:
        def measured(streams, start, out, path, engine):
            assert start == 12.5 and path == profile and engine == "newton-mujoco"
            return invoke()
        monkeypatch.setattr(ablation.cal, "run_window", measured)
        monkeypatch.setattr(ablation.cal.replay, "_replay", lambda *args: pytest.fail("Wrong unmeasured path"))
    else:
        def unmeasured(streams, start, out, name, engine):
            assert start == 12.5 and name == "offline_candidate"
            np.savetxt(out / "pressure.csv", [[.1, 0.], [10., 1.]], delimiter=",", header="t,p")
            np.savetxt(out / "rates.csv", [[.1, 0., 0., 0.], [10., 0., 0., 0.]], delimiter=",", header="t,x,y,z")
            return invoke()
        monkeypatch.setattr(ablation.cal.replay, "_replay", unmeasured)
        monkeypatch.setattr(ablation.cal, "run_window", lambda *args: pytest.fail("Default must not time"))
        monkeypatch.setattr(ablation.cal, "horizon_metrics", lambda *args: {"measured": False})
    row = ablation.replay_candidate_window({}, 12.5, folder, profile, "instant_motor", measure_cost)
    assert row["horizons"]["measured"] is measure_cost
    assert seen == [str(profile.resolve())]
    assert t200.thruster_response is original_response


def test_extra_profile_is_expanded_and_unchanged(tmp_path):
    path = tmp_path / "prior.json"
    profile = ablation.cal.candidates()["standard"]
    path.write_text(json.dumps({"offline_candidate": profile}))
    assert ablation.load_extra_profile(path) == profile


@pytest.mark.parametrize("payload", [
    {"wrong": {}}, {"offline_candidate": {}},
    {"offline_candidate": {"extends": "bluerov2_standard"}},
    {"offline_candidate": [], "other": {}},
])
def test_invalid_extra_profile_rejected(tmp_path, payload):
    path = tmp_path / "prior.json"
    path.write_text(json.dumps(payload))
    with pytest.raises(ValueError):
        ablation.load_extra_profile(path)


def test_summary_uses_measured_pool_and_omits_cost_for_accuracy_only(tmp_path):
    score = {
        "objective": .25, "contact_steps": 0,
        "horizons": {str(h): {"relative_depth_m": {"rmse": [.125]},
                             "rates_rad_s": {"rmse": [.1, .2, .3]}} for h in (1, 3, 5, 10)},
        "cost": {"p50_ms": .2, "p99_ms": .4, "over_budget_fraction": .005},
    }
    path = tmp_path / "summary.md"
    ablation.write_summary({"timing_measured": True, "pooled": {"candidate": score}}, path)
    text = path.read_text()
    assert "0.2000/0.4000" in text and "0.500%" in text
    score.pop("cost")
    ablation.write_summary({"timing_measured": False, "pooled": {"candidate": score}}, path)
    text = path.read_text()
    assert "No timing was collected" in text
    assert "P50/P99" not in text
