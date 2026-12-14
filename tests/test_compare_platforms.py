"""Pure contract tests and tiny bounded child tests for comparator collection."""

import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import pytest

spec = importlib.util.spec_from_file_location("compare_platforms", Path(__file__).resolve().parents[1] / "tools/compare_platforms.py")
compare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(compare)


@pytest.fixture
def manifest(tmp_path):
    config = tmp_path / "config.json"
    config.write_text("{}\n")
    conditions = dict(vehicle="sphere-installation-smoke", geometry_sha256="0" * 64, physical_parameters_sha256="1" * 64, input_sha256="2" * 64, initial_state={"position_m": [0, 0, -1]}, timestep_s=.01, duration_s=.02, warmup_s=0, sensors={}, rendering="off", control_path="no controller")
    run = dict(id="a-1", platform="a", repeat=1, command=[sys.executable, "-c", "print('READY')"], cwd=str(tmp_path), configuration_path=str(config), configuration_sha256=hashlib.sha256(config.read_bytes()).hexdigest(), process_scope="native_tree", timeout_s=2, ready_marker="READY", conditions=copy.deepcopy(conditions))
    second = copy.deepcopy(run); second.update(id="b-1", platform="b")
    return dict(schema_version=1, purpose="comparison", conditions=conditions, runs=[run, second])


def payload(manifest):
    return dict(condition_sha256=compare.digest(manifest["conditions"]), warmup_s=0, steps=2, simulated_seconds=.02, wall_seconds=.04, compute_ms=[.1, .3], deadline_misses=0)


def test_canonical_conditions_and_valid_pair(manifest):
    assert compare.validate_manifest(manifest) == compare.digest(manifest["conditions"])
    assert compare.digest({"a": 1, "b": 2}) == compare.digest({"b": 2, "a": 1})


@pytest.mark.parametrize("change", ["conditions", "repeat", "config", "command", "scope", "nan"])
def test_rejects_unpaired_or_ambiguous_runs(manifest, change):
    run = manifest["runs"][1]
    if change == "conditions":
        run["conditions"]["rendering"] = "on"
    elif change == "repeat":
        run["repeat"] = 2
    elif change == "config":
        run["configuration_sha256"] = "f" * 64
    elif change == "command":
        run["command"] = "echo READY"
    elif change == "scope":
        run["process_scope"] = "container simulator"
    else:
        manifest["conditions"]["timestep_s"] = float("nan")
    with pytest.raises(ValueError):
        compare.validate_manifest(manifest)


def test_comparison_requires_multiple_platforms_and_complete_repeat_sets(manifest):
    manifest["runs"] = manifest["runs"][:1]
    with pytest.raises(ValueError):
        compare.validate_manifest(manifest)
    manifest["purpose"] = "smoke"
    compare.validate_manifest(manifest)


def test_missing_metrics_are_null_with_reasons(manifest):
    result = compare.adapter_metrics(None, compare.digest(manifest["conditions"]), manifest["conditions"])
    assert all(x["value"] is None and x["reason"] for x in result.values())


def test_measured_window_and_percentiles_are_explicit(manifest):
    result = compare.adapter_metrics(payload(manifest), compare.digest(manifest["conditions"]), manifest["conditions"])
    assert result["rtf"]["value"] == .5
    assert result["steps_per_s"]["value"] == 50
    assert result["compute_ms"]["value"]["p50"] == pytest.approx(.2)
    assert result["deadline_misses"]["value"] == 0
    assert result["sensor_drops"]["value"] is None


@pytest.mark.parametrize("change", ["identity", "duration", "warmup", "samples", "negative", "deadline"])
def test_adapter_rejects_unpaired_window_and_invalid_samples(manifest, change):
    value = payload(manifest)
    if change == "identity": value["condition_sha256"] = "f" * 64
    elif change == "duration": value["simulated_seconds"] = .01
    elif change == "warmup": value["warmup_s"] = 5
    elif change == "samples": value["compute_ms"] = [.1]
    elif change == "negative": value["control_latency_ms"] = [-1]
    else: value["deadline_misses"] = 3
    with pytest.raises(ValueError):
        compare.adapter_metrics(value, compare.digest(manifest["conditions"]), manifest["conditions"])


def test_gpu_absence_is_explicit(monkeypatch):
    monkeypatch.setattr(compare.shutil, "which", lambda _: None)
    value, reason = compare.gpu_memory({123})
    assert value is None and "unavailable" in reason


def test_collect_tiny_child_and_preserve_log(manifest, tmp_path):
    run = manifest["runs"][0]
    run["command"] = [sys.executable, "-u", "-c", "import time; print('READY'); time.sleep(.08)"]
    report = compare.collect_run(run, manifest["conditions"], compare.digest(manifest["conditions"]), tmp_path, interval=.05)
    assert report["valid"] and report["returncode"] == 0
    assert report["startup_s"]["value"] is not None
    assert report["cpu_seconds"]["value"] >= 0
    assert report["peak_compute_vram_mib"]["value"] is None
    assert report["metrics"]["rtf"]["value"] is None
    assert "READY" in (tmp_path / "a-1.log").read_text()


def test_launcher_does_not_masquerade_as_simulator_resources(manifest, tmp_path):
    run = manifest["runs"][0]; run["process_scope"] = "launcher_only"
    report = compare.collect_run(run, manifest["conditions"], compare.digest(manifest["conditions"]), tmp_path, interval=.05)
    for name in ("cpu_seconds", "cpu_percent_one_core", "peak_tree_rss_mib", "peak_compute_vram_mib"):
        assert report[name]["value"] is None


def test_timeout_is_bounded_and_not_valid(manifest, tmp_path):
    run = manifest["runs"][0]
    run["command"] = [sys.executable, "-c", "import time; time.sleep(2)"]
    run["timeout_s"] = .05
    report = compare.collect_run(run, manifest["conditions"], compare.digest(manifest["conditions"]), tmp_path, interval=.05)
    assert report["timed_out"] and not report["valid"]
    assert report["startup_s"]["value"] is None


def test_launch_failure_is_an_explicit_missing_record(manifest, tmp_path, monkeypatch):
    def fail(*args, **kwargs):
        raise FileNotFoundError("test missing simulator executable")
    monkeypatch.setattr(compare.subprocess, "Popen", fail)
    report = compare.collect_run(manifest["runs"][0], manifest["conditions"], compare.digest(manifest["conditions"]), tmp_path)
    assert not report["valid"]
    assert report["returncode"] is None
    assert report["cpu_seconds"]["value"] is None
    assert "missing simulator" in report["launch_error"]


def test_revalidate_config_before_launch(manifest, tmp_path, monkeypatch):
    compare.validate_manifest(manifest)
    Path(manifest["runs"][0]["configuration_path"]).write_text("changed")
    report = compare.collect_run(manifest["runs"][0], manifest["conditions"], compare.digest(manifest["conditions"]), tmp_path)
    assert not report["valid"] and "configuration changed" in report["launch_error"]


def engine_module():
    spec = importlib.util.spec_from_file_location("compare_engines", Path(__file__).resolve().parents[1] / "tools/compare_engines.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_engine_windows_require_explicit_copy_and_bounded_complete_steps(tmp_path):
    module = engine_module()
    source = tmp_path / "scene.xml"; source.write_text("<mujoco/>")
    profile = tmp_path / "profile.json"; profile.write_text("{}")
    config = dict(scene_path=str(source), profile_path=str(profile), timestep_s=.0005, duration_s=.1, warmup_s=.02, current_world_mps=[0, 0, 0], command=[0] * 6, readback="world_pose_com_twist_each_step")
    module.validate_config(config)
    for key, value in (("duration_s", 2), ("duration_s", .1001), ("warmup_s", 0), ("command", [0] * 5), ("readback", "device-only")):
        bad = {**config, key: value}
        with pytest.raises(ValueError): module.validate_config(bad)


def test_scene_bundle_freezes_include_and_asset_bytes(tmp_path):
    module = engine_module()
    (tmp_path / "scene.xml").write_text('<mujoco><include file="body.xml"/></mujoco>')
    (tmp_path / "body.xml").write_text('<mujocoinclude><mesh file="hull.obj"/></mujocoinclude>')
    (tmp_path / "hull.obj").write_text("v 0 0 0\n")
    before = module.scene_bundle(tmp_path / "scene.xml")
    assert len(before) == 3
    (tmp_path / "hull.obj").write_text("v 1 0 0\n")
    assert before != module.scene_bundle(tmp_path / "scene.xml")
    (tmp_path / "hull.obj").unlink()
    with pytest.raises(ValueError): module.scene_bundle(tmp_path / "scene.xml")


def test_prepare_rotates_matched_engines_with_one_config(tmp_path, monkeypatch):
    module = engine_module()
    fake = tmp_path / "root"
    (fake / "uuv_mujoco/scenes").mkdir(parents=True)
    (fake / "uuv_mujoco/config").mkdir()
    (fake / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml").write_text("<mujoco/>")
    (fake / "uuv_mujoco/config/sim_profiles_bluerov2.json").write_text("{}")
    monkeypatch.setattr(module, "ROOT", fake)
    monkeypatch.setattr(module, "version", lambda name: "test-version")
    path = module.prepare(tmp_path / "prepared")
    value = json.loads(path.read_text())
    assert len(value["runs"]) == 9
    assert [x["platform"] for x in value["runs"][:3]] == ["native", "newton-cpu", "mjwarp"]
    assert [x["platform"] for x in value["runs"][3:6]] == ["newton-cpu", "mjwarp", "native"]
    assert len({x["configuration_sha256"] for x in value["runs"]}) == 1
    compare.validate_manifest(value)
