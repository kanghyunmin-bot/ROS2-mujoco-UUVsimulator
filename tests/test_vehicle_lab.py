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
