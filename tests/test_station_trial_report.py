"""Avoid mixing instrumentation coverage, control validity and physical deadlines."""
import pytest
from tools.station_trial_report import resource_window, validate_station


def test_resource_coverage_excludes_startup_and_stale_intervals():
    rows = [dict(monotonic_s=float(i), rss_mib=i, compute_vram_mib=None,
                 cpu_pct=70. if i > 2 else 220.) for i in range(104)]
    result = resource_window(rows, 2., 100.)
    assert result["mean_cpu_pct"] == pytest.approx(70.)
    assert result["peak_rss_mib"] == 101
    assert result["vram_samples"] == 0
    assert result["peak_compute_vram_mib"] is None
    with pytest.raises(ValueError):
        resource_window(rows[:45]+rows[51:], 2., 100.)
    with pytest.raises(ValueError):
        resource_window(rows[:70], 2., 100.)


def test_motion_profile_and_neutral_release_are_matched():
    motion = dict(engine="mujoco", profile="bluerov2_cfd", vehicle="bluerov2_standard", armed=False, passed=10)
    station = dict(engine="mujoco", end_armed=False, manual_disarmed=True, motion="10/10 passed",
                   samples=[dict(axis=name, direction=d, passed=True, released=dict(pwm=[1500]*6))
                            for name in ("surge", "sway", "up", "yaw") for d in (-1, 1)],
                   decode_errors=[], sensors={name: {"packets": 200} for name in ("imu","bar30","ping360","dvl")})
    validate_station(station, motion, "mujoco")
    with pytest.raises(ValueError):
        validate_station(station, {**motion, "profile": "other"}, "mujoco")
    station["samples"][0]["released"]["pwm"][0] = 1600
    with pytest.raises(ValueError):
        validate_station(station, motion, "mujoco")


def test_functional_success_does_not_override_compute_or_delivery_failure():
    from tools.station_trial_report import meets_targets
    good = dict(passes_rate=True, passes_rtf=True, passes_compute=True, clock_gaps=0, imu_discontinuities=0,
                bar30_discontinuities=0, dvl_discontinuities=0, ping360_discontinuities=0)
    assert meets_targets(good)
    for name in good:
        flipped = {**good, name: not good[name]}
        assert not meets_targets(flipped)


def test_phase_summary_respects_rounded_window_means():
    from tools.station_trial_report import phase_medians
    assert phase_medians("disabled")["phase_total_ms"] is None
    log = """[runtime] step stats: hz=2000.1 total=0.38ms mj_step=0.24ms wrenches=0.04ms ros_publish=0.07ms
ignored total=1.0ms
[runtime] step stats: hz=1999.9 total=0.42ms mj_step=0.23ms wrenches=0.06ms ros_publish=0.09ms"""
    result = phase_medians(log)
    assert result["phase_windows"] == 2
    assert result["phase_total_ms"] == pytest.approx(.4)
    assert result["phase_mj_step_ms"] == pytest.approx(.235)
    assert result["phase_ros_publish_ms"] == pytest.approx(.08)


def test_worst_late_finish_can_be_a_short_step(tmp_path):
    import numpy as np
    from tools.station_trial_report import worst_lateness
    path = tmp_path / "sample.bin"
    np.array([[0., 0., .0003, .0005], [.0005, .0007, .0012, .0005],
              [.001, .002, .0021, .0005]], dtype="=f8").tofile(path)
    result = worst_lateness(path, 0., .003)
    assert result["consecutive_late_through_peak"] == 2
    assert result["worst_step_start_offset_ms"] == pytest.approx(1.)
    assert result["worst_step_compute_ms"] == pytest.approx(.1)
