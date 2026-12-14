"""Passive observation accounting without station processes or CUDA."""
import json
import struct
from tools.observe_station import Recorder, panel_coverage, resource_report, trace_bounds


def test_panel_unknown_is_not_disarmed_and_stale_is_unavailable():
    result = panel_coverage([(0., dict(online=True, armed=False)),
                             (1., dict(online=False, armed=None)),
                             (1.5, dict(online=True, armed=False))], 0., 2.)
    assert result["online_s"] == 1.
    assert result["armed_false_s"] == 1.
    assert result["armed_unknown_s"] == .5
    assert result["unobserved_or_stale_s"] == .5
    assert result["online_fraction"] == .5


def test_trace_bounds_ignore_partial_record(tmp_path):
    path = tmp_path / "steps.bin"
    assert trace_bounds(path) is None
    first = (1., 1.1, 1.2, .0005)
    last = (2., 2.1, 2.2, .0005)
    path.write_bytes(struct.pack("=8d", *first, *last) + b"partial")
    assert trace_bounds(path) == (first, last, 2)


def test_resource_summary_discloses_missing_intervals(tmp_path):
    path = tmp_path / "resources.jsonl"
    rows = [dict(monotonic_s=t, cpu_pct=cpu, rss_mib=rss, compute_vram_mib=gpu)
            for t, cpu, rss, gpu in [(0., None, 10., None), (1., 50., 11., 100.),
                                     (2., 70., 12., None), (7., 80., 15., 120.)]]
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    result = resource_report(path, 0., 8.)
    assert result["covered_wall_s"] == 2.
    assert result["coverage_fraction"] == .25
    assert result["mean_cpu_pct"] == 60.
    assert result["peak_compute_vram_mib"] == 120.


def test_recorder_tracks_armed_violation_and_packet_loss_without_commands(tmp_path):
    recorder = Recorder(tmp_path)
    recorder.record("vehicle", dict(seq=0, armed=None, connected=False))
    assert not recorder.unexpected_armed
    recorder.record("imu", dict(seq=4, capture_s=1.))
    recorder.record("imu", dict(seq=6, capture_s=1.002))
    recorder.record("vehicle", dict(seq=1, armed=True, connected=True))
    assert recorder.unexpected_armed
    report = recorder.report(0., 1.e12)
    assert report["streams"]["imu"]["sequence_discontinuities"] == 1
    raw = [json.loads(line) for line in (tmp_path / "observations.jsonl").read_text().splitlines()]
    assert len(raw) == 4
    assert raw[0]["packet"]["armed"] is None
    recorder.raw.close()
    recorder.error_file.close()
