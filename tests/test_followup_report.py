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
