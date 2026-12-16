"""Do not count warmup samples or accept a partial process trace."""
import pytest

from tools.wrench_replay.feedback_timing import summarize


def test_post_warmup_cpu_scope_and_percentiles(tmp_path):
    path = tmp_path / "step.csv"
    path.write_text("5,2048,123\n10,0\n20,2\n30,7\n50,17\n")
    row = summarize(path, 3, .0005, 1)
    assert row["steps"] == 2 and row["cpu_pct"] == 50.
    assert row["rss_peak_mib"] == 2. and row["p50_us"] == pytest.approx(.015)
    with pytest.raises(ValueError):
        summarize(path, 4, .0005, 1)
    with pytest.raises(ValueError):
        summarize(path, 3, .0005, 3)
