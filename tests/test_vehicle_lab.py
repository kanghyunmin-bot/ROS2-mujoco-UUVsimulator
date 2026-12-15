"""Check that incomplete or unverified results cannot be published."""
import json
from pathlib import Path

import pytest

from tools import vehicle_lab as lab


def test_run_directory_is_fresh_and_outside_inputs(tmp_path, monkeypatch):
    source = tmp_path / "inputs"
    source.mkdir()
    with pytest.raises(ValueError, match="outside"):
        lab.build(source, source / "new")
    monkeypatch.setattr(lab, "inspect_source", lambda *a, **k: {"kind": "dfki", "errors": []})
    with pytest.raises(FileExistsError):
        lab.build(source, tmp_path)

    def interrupt(*args):
        raise RuntimeError("interrupted")

    monkeypatch.setattr(lab, "onboard", interrupt)
    with pytest.raises(RuntimeError, match="interrupted"):
        lab.build(source, tmp_path / "aborted")
    assert not (tmp_path / "aborted/result.json").exists()


def test_selection_and_contact_are_checked_before_publication(tmp_path):
    root = tmp_path / "fit"
    root.mkdir()
    samples = {h: {"relative_depth_m": {"rmse": [.123]}} for h in ("1", "3", "5", "10")}
    pooled = {k: {"contact_steps": 0, "horizons": samples} for k in ("standard", "test")}
    record = {"selected": "test", "regression": {"pooled": pooled}, "training": {"pooled": pooled}}
    record["regression"]["pooled"]["test"]["contact_steps"] = 1
    (root / "newton-mujoco-results.json").write_text(json.dumps(record))
    assert lab.onboard_summary(tmp_path, "test")["requires_review"]
    with pytest.raises(ValueError, match="Unexpected candidate"):
        lab.onboard_summary(tmp_path, "wrong")


def test_synthetic_import_reload_and_tamper_check(tmp_path):
    from xml.etree import ElementTree
    from tools.vehicle_example import create

    source, output = tmp_path / "example", tmp_path / "portable"
    create(source)
    result = lab.build(source, output, evaluations=2)
    assert result["kind"] == "import" and result["trials"] == ["turn"]
    assert len(result["metrics"]) == 6 and not result["requires_review"]
    assert "Synthetic" in result["notes"][0]
    assert len(ElementTree.parse(output / "comparison.svg").findall(".//{*}polyline")) == 12
    records = json.loads((output / "horizons.json").read_text())
    assert {r["horizon_s"] for r in records} == {1, 3, 5, 10}
    assert {r["trial"] for r in records} == {"turn"}
    source.rename(tmp_path / "moved")
    assert lab.replay(output)["max_absolute_difference"] == 0
    (output / "vehicle/profiles.json").write_text("{}")
    with pytest.raises(ValueError, match="changed"):
        lab.replay(output)


@pytest.mark.parametrize("kind", ["package", "import"])
def test_custom_cuda_uses_native_selection_and_reports_screen(tmp_path, monkeypatch, kind):
    from tools import vehicle_package
    info = dict(kind=kind, name="Custom", errors=[], holdout=["turn"], warnings=[])
    monkeypatch.setattr(lab, "inspect_source", lambda *a, **k: info)

    def run(*args, **kwargs):
        assert kwargs.get("device") == "cuda"
        return dict(cuda_screen={"training_only": True}, selected="initial")

    monkeypatch.setattr(vehicle_package, "calibrate", run)
    result = lab.build(tmp_path / "inputs", tmp_path / "out", device="cuda")
    assert result["cuda_screen"]["training_only"] and result["selected"] == "initial"


def test_unknown_device_rejected_before_build(tmp_path, monkeypatch):
    monkeypatch.setattr(lab, "inspect_source", lambda *a, **k: {"kind": "import", "errors": []})
    with pytest.raises(ValueError, match="device"):
        lab.build(tmp_path / "inputs", tmp_path / "out", device="another")
    assert not (tmp_path / "out").exists()


def test_earlier_cpu_result_uses_frozen_contract_hash(tmp_path, monkeypatch):
    root = tmp_path / "fit"
    root.mkdir()
    (root / "standard.json").write_text("{}")
    result = dict(kind="dfki", source=str(tmp_path), device="cpu", selected="standard", trials=["7m"])
    (tmp_path / "result.json").write_text(json.dumps(result))
    fingerprint = lab.fit.cal.sha256(root / "standard.json")
    (root / "contract.json").write_text(json.dumps({"profile_hashes": {"standard": fingerprint}}))
    monkeypatch.setattr(lab.fit, "setup_environment", lambda: None)
    monkeypatch.setattr(lab.fit, "check_freeze", lambda *_: "standard")

    def verified(*args):
        raise RuntimeError("reached replay")

    monkeypatch.setattr(lab.fit, "trial_windows", verified)
    with pytest.raises(RuntimeError, match="reached replay"):
        lab.replay(tmp_path)
    (root / "standard.json").write_text("changed")
    with pytest.raises(ValueError, match="profile changed"):
        lab.replay(tmp_path)
