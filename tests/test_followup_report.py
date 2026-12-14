"""Keep timing and data integrity gates separate from numerical completeness."""
import json

import pytest

from tools.followup_report import SENSORS, _station_summary


def test_three_trial_median_does_not_mask_a_failed_repeat(tmp_path):
    rows = []
    for device, engines in (("cpu", ("mujoco", "newton-mujoco")), ("cuda", ("newton-mujoco",))):
        folder = tmp_path / device / "report"
        folder.mkdir(parents=True)
        rows.clear()
        for engine in engines:
            for i in (1, 2, 3):
                rows.append(dict(engine=engine, device=device, cuda_graph=device == "cuda", repeat=i,
                                 revision="a"*40, wall_s=600, trace_sha256=f"{engine}-{device}-{i}",
                                 passes_rate=i != 1, passes_compute=True, passes_rtf=True, clock_gaps=0,
                                 completed=1200000 - int(i == 1), hz=2000 - int(i == 1)/600,
                                 rtf=1. - int(i == 1)/1200000, p50_ms=.1, p95_ms=.3, p99_ms=.4,
                                 p99_9_ms=.6, max_lateness_ms=i, over_budget_pct=.2, late_finish_pct=3.,
                                 mean_cpu_pct=70., peak_rss_mib=900.,
                                 **{k+"_discontinuities": 0 for k in SENSORS}))
        (folder / "station-trials.json").write_text(json.dumps(rows))
    paths = [("Current", tmp_path / "cpu", tmp_path / "cuda")]
    summary = list(_station_summary(paths))
    assert len(summary) == 3
    for row in summary:
        assert row["hz"] == 2000 and row["passes"] == 2
        assert row["steps"] == 3599999 and row["maximum_lateness_ms"] == 3
    rows[1]["trace_sha256"] = rows[0]["trace_sha256"]
    (folder / "station-trials.json").write_text(json.dumps(rows))
    with pytest.raises(ValueError, match="Duplicate"):
        list(_station_summary(paths))


def test_phase_origin_uses_first_trace_tick_not_first_in_window(tmp_path, monkeypatch):
    import numpy as np
    from tools import followup_report as report

    monkeypatch.setattr(report, "MODES", (("Native CPU", "mujoco", "cpu"),))
    folder = tmp_path / "mujoco-1"
    folder.mkdir()
    path = folder / "steps.bin"
    data = np.zeros((13, 4))
    data[:, 3] = .0005
    data[:, 1] = data[:, 0] = np.arange(13)
    data[:, 2] = data[:, 1] + .0002
    data[7, 2] += .001
    data[5, 2] = 4.9999
    data[5, :2] = 4.9997
    data.tofile(path)
    (tmp_path / "report").mkdir()
    rows = [dict(engine="mujoco", repeat=1, completed=7, trace_sha256=report.digest(path))]
    (tmp_path / "report/station-trials.json").write_text(json.dumps(rows))
    phases = list(report._phase_costs(tmp_path, None))
    assert sum(r["n"] for r in phases) == 7
    assert [r["compute_over"] for r in phases] == [0, 0, 1, 0, 0]
    path.write_bytes(b"tampered")
    with pytest.raises(ValueError, match="trace changed"):
        list(report._phase_costs(tmp_path, None))
