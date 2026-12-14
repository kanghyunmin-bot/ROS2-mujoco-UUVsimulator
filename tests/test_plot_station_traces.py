"""Station plot input contracts and reproducible output without simulation."""

import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from tools.plot_station_traces import load_groups, summarize, write_results


def _record(repeat=1, **overrides):
    return {"engine": "newton-mujoco", "revision": "abc123", "repeat": repeat, "wall_s": 600,
            "p50_ms": .2, "p95_ms": .4, "p99_ms": .6, "over_budget_pct": 3,
            "late_finish_pct": 5, "mean_cpu_pct": 40, "peak_rss_mib": 500,
            "peak_compute_vram_mib": 0, "vram_samples": 5, "resource_coverage_s": 599,
            "worst_step_start_offset_ms": 4, "worst_step_compute_ms": .75, **overrides}


def _write(path, records):
    path.write_text(json.dumps(records), encoding="utf-8")
    return path


def test_output_preserves_per_run_variation_and_missing_fields(tmp_path):
    source = _write(tmp_path / "station-trials.json", [_record(), _record(2, p50_ms=.4, vram_samples=0)])
    rows, sources = load_groups([f"baseline=idle-tail={source}"])
    assert rows[0]["p99_9_ms"] is None
    assert rows[0]["peak_compute_vram_mib"] == 0
    assert rows[1]["peak_compute_vram_mib"] is None
    assert rows[0]["resource_coverage_pct"] == pytest.approx(100 * 599 / 600)
    summary = summarize(rows)[0]
    assert summary["metrics"]["p50_ms"] == pytest.approx({"count": 2, "median": .3, "min": .2, "max": .4})
    output = tmp_path / "result"
    write_results(output, rows, sources, ["example"])
    report = json.loads((output / "station-plots.json").read_text())
    assert report["scenario"] == "idle-tail"
    assert report["sources"][0]["sha256"]
    with (output / "station-plots.csv").open() as stream:
        csv_rows = list(csv.DictReader(stream))
    assert len(csv_rows) == 2
    assert csv_rows[0]["p99_9_ms"] == ""
    for name in ("compute.svg", "deadlines.svg", "resources.svg", "worst-lateness.svg"):
        root = ET.parse(output / name).getroot()
        assert root.tag.endswith("svg")
    assert "Unavailable" in (output / "compute.svg").read_text()
    assert "same step" in (output / "worst-lateness.svg").read_text()
    with pytest.raises(FileExistsError):
        write_results(output, rows, sources, [])


def test_multiple_labels_keep_same_engine_and_revision_separate(tmp_path):
    a = _write(tmp_path / "a.json", [_record()])
    b = _write(tmp_path / "b.json", [_record(mean_cpu_pct=85)])
    rows, _ = load_groups([f"cpu=dynamic={a}", f"gpu=dynamic={b}"])
    groups = summarize(rows)
    assert [g["label"] for g in groups] == ["cpu", "gpu"]
    assert [g["metrics"]["mean_cpu_pct"]["median"] for g in groups] == [40, 85]


def test_refuses_mixed_scenarios_duplicate_runs_and_mixed_revision(tmp_path):
    first = _write(tmp_path / "a.json", [_record()])
    second = _write(tmp_path / "b.json", [_record(2, revision="def456")])
    with pytest.raises(ValueError, match="same acquisition scenario"):
        load_groups([f"a=idle-tail={first}", f"b=dynamic={second}"])
    with pytest.raises(ValueError, match="Duplicate trial"):
        load_groups([f"a=dynamic={first}", f"a=dynamic={first}"])
    with pytest.raises(ValueError, match="mixes revisions"):
        load_groups([f"a=dynamic={first}", f"a=dynamic={second}"])


def test_rejects_nonfinite_or_invalid_coverage(tmp_path):
    path = _write(tmp_path / "bad.json", [_record(p99_ms=float("nan"))])
    with pytest.raises(ValueError, match="finite"):
        load_groups([f"a=idle-tail={path}"])
    _write(path, [_record(resource_coverage_s=601)])
    with pytest.raises(ValueError, match="coverage"):
        load_groups([f"a=idle-tail={path}"])
