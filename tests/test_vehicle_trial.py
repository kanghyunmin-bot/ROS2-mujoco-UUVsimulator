"""Comparison metrics must preserve phase, frame and equal-input constraints."""

import json
import numpy as np
import pytest

from tools.vehicle_trial import DT, FIELDS, compare, digest, errors, timing, waveform


def test_pwm_direction_and_release():
    pulses = waveform("cycle", 400)
    assert np.all(pulses[:35] == [1555, 1555, 1555, 1555, 1500, 1500])
    assert np.all(pulses[70:100] == 1500)
    assert np.all(pulses[200:235, 4:] == 1445)
    assert np.all((pulses-1500).sum(axis=0) == 0)
    assert np.all(waveform("rest", 1) == 1500)
    with pytest.raises(ValueError):
        waveform("unsupported", 1)


def test_strict_budget_and_no_claim_for_unpaced_deadlines():
    metrics = timing([499_000, 500_000, 501_000, 510_000])
    assert metrics["over_budget_pct"] == 50.
    assert metrics["late_finish_pct"] is None
    with pytest.raises(ValueError):
        timing([np.nan])


def test_attitude_sign_geodesic_and_vector_error():
    a = np.zeros((10, len(FIELDS)))
    a[:, 4] = 1.
    b = a.copy()
    b[:, 4] = -1.
    b[:, 1:4] = [3., 0., 4.]
    result = errors(a, b)
    assert result["position_m"] == 5.
    assert result["depth_m"] == 4.
    assert result["attitude_rad"] == 0.
    b[:, 4:8] = [np.cos(.25), 0., 0., np.sin(.25)]
    assert errors(a, b)["attitude_rad"] == pytest.approx(.5)
    b[0, 0] += DT
    with pytest.raises(ValueError, match="misaligned"):
        errors(a, b)


def test_score_rejects_different_inputs_and_separates_events(tmp_path):
    trace = np.zeros((2000, len(FIELDS)))
    trace[:, 0] = np.arange(1, 2001) * DT
    trace[:, 4] = 1.
    attrs = dict(scenario="rest", profile="bluerov2_cfd", n=len(trace), dt_s=DT, input_sha256="one",
                 profile_sha256="profile", scene_sha256="scene", initial_pose=[], initial_twist=[],
                 actuator_order=[], wiring="standard")
    a, b = tmp_path/"a", tmp_path/"b"
    for folder in (a, b):
        folder.mkdir()
        if folder == b:
            trace[-1, 14] = 1.
        np.savez(folder/"trace.npz", state=trace, pwm=waveform("rest", 100))
        attrs.update(trace_sha256=digest(folder/"trace.npz"))
        (folder/"metrics.json").write_text(json.dumps(attrs))
    limits = tmp_path/"limits.json"
    limits.write_text(json.dumps({"smooth_open_water": {"absolute_rmse_1_to_10_s": {"position_m": .01}}}))
    row, = compare(a, b, tmp_path/"result.json", limits)
    assert row["passes"] is None and row["contact_mismatches"] == 1
    attrs["input_sha256"] = "two"
    (b/"metrics.json").write_text(json.dumps(attrs))
    with pytest.raises(ValueError, match="Different input_sha256"):
        compare(a, b, tmp_path/"wrong.json", limits)


def test_cycle_excites_all_requested_axes():
    # Production raw replay wiring and the Standard6 site directions. A
    # dashboard's FCU PWM display is upstream of this sign conversion.
    pwm = waveform("cycle", 400)[::100, :] - 1500
    scene = pwm * [-1, -1, 1, 1, 1, 1]
    axes = np.array([[-1,-1,1,1,0,0], [-1,1,-1,1,0,0],
                     [0,0,0,0,-1,-1], [-1,1,1,-1,0,0]])
    projected = scene @ axes.T
    assert np.all(np.diag(projected) > 0)
    np.testing.assert_array_equal(projected, np.diag(np.diag(projected)))


def test_custom_trial_manifest_identifies_applied_inertia(tmp_path):
    from tools.vehicle_trial import PLANT, run
    path = tmp_path / "synthetic.json"
    profile = json.loads((PLANT / "config/sim_profiles_bluerov2.json").read_text())["bluerov2_standard"]
    profile.update(added_mass_linear=[.3, .2, .4], added_mass_angular=[.001, .002, .001])
    path.write_text(json.dumps({"synthetic": profile}))
    report = run(tmp_path / "run", "mujoco", "cycle", 1, .5, "synthetic", profile_file=path)
    assert report["profile_sha256"] == digest(path)
    assert report["added_mass_diag"] == [.3, .2, .4, .001, .002, .001]


def test_cad_digest_includes_generated_geometry_without_changing_prior_scene_digest():
    from tools.vehicle_trial import PLANT, scene_digest

    stock = digest(PLANT / "scenes/bluerov2_research_pool_scene.xml")
    assert scene_digest({}) == stock
    profile = {"displacement_source": "bluerov2_cad"}
    assert scene_digest(profile) != stock
    assert scene_digest(profile) == scene_digest(profile)


def test_replay_accepts_only_complete_six_channel_pwm(tmp_path):
    from tools.vehicle_trial import recorded_pwm

    path = tmp_path / "commands.csv"
    header = ",".join(f"pwm{i}_us" for i in range(1, 7))
    row = "1366,1366,1634,1634,1500,1500"
    path.write_text(f"{header}\n{row}\n{row}\n")
    assert recorded_pwm(path, 2).tolist() == [[1366, 1366, 1634, 1634, 1500, 1500]] * 2
    with pytest.raises(ValueError):
        recorded_pwm(path, 3)
    for invalid in (row + ",1500", row.replace("1366", "0"), row.replace("1366", "1500.5"),
                    row.replace("1366", "nan")):
        path.write_text(f"{header}\n{invalid}\n")
        with pytest.raises(ValueError):
            recorded_pwm(path, 1)
    path.write_text(f"{header[::-1]}\n{row}\n")
    with pytest.raises(ValueError):
        recorded_pwm(path, 1)


def test_recorded_schedule_has_full_duration_score_without_open_water_gate(tmp_path):
    # A contact after the first standard horizon must not disappear from the report.
    trace = np.zeros((4000, len(FIELDS)))
    trace[:, 0] = np.arange(1, 4001) * DT
    trace[:, 4] = 1.
    folders = (tmp_path / "cpu", tmp_path / "cuda")
    for index, folder in enumerate(folders):
        folder.mkdir()
        trace[-1, 14] = index
        path = folder / "trace.npz"
        np.savez(path, state=trace, pwm=waveform("rest", 200))
        attrs = dict(scenario="recorded", profile="bluerov2_cad", n=len(trace), dt_s=DT,
                     input_sha256="same", profile_sha256="same", scene_sha256="same",
                     initial_pose=[], initial_twist=[], actuator_order=[], wiring="standard", trace_sha256=digest(path))
        (folder / "metrics.json").write_text(json.dumps(attrs))
    limits = tmp_path / "limits.json"
    limits.write_text(json.dumps({"smooth_open_water": {"absolute_rmse_1_to_10_s": {"position_m": .01}}}))
    scores = compare(*folders, tmp_path / "result.json", limits)
    assert [r["seconds"] for r in scores] == [1, 2]
    assert scores[-1]["passes"] is None and scores[-1]["contact_mismatches"] == 1
