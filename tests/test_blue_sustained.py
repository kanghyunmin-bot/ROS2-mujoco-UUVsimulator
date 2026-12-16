"""Clock continuity and stimulus coverage must come from observed records."""
import pytest

from tools.blue_sustained import clock_path, stimulus


def test_clock_comparison_detects_loss_on_either_side(tmp_path):
    path = tmp_path / "clock.csv"
    header = "epoch,seq,sim_ns,received_ns,published_ns\n"
    rows = [f"0,{i},{i*10_000_000},{i*100},{i*100+1}\n" for i in range(5)]
    path.write_text(header + "".join(rows))
    observed = [[i*10_000_000] for i in (0, 1, 3, 4)]
    result = clock_path(path, observed, 0, .05)
    assert result["observer_missing"] == 1 and not result["continuous"]
    path.write_text(header + "".join(rows[:2] + rows[3:]))
    result = clock_path(path, observed, 0, .05)
    assert result["observer_missing"] == 0 and not result["continuous"]
    assert result["sequence_errors"] == 1
    path.write_text(header + "".join(rows))
    assert clock_path(path, [[i*10_000_000] for i in range(5)], 0, .05)["continuous"]
    assert not clock_path(path, observed, 0, .10)["continuous"]
    with pytest.raises(ValueError):
        clock_path(path, observed, 0, 0)


def test_extending_the_clock_does_not_extend_a_short_command():
    active = [1500, 1500, 1500, 1500, 1600, 1500]
    rows = [[i*10**9, active] for i in (18, 22, 26, 30, 35, 43)]
    assert stimulus(rows, 14, 120)["inactive_windows"] > 0
    rows.extend([[i*10**9, active] for i in range(46, 134, 4)])
    assert stimulus(rows, 14, 120)["inactive_windows"] == 0


def test_segment_rates_keep_late_degradation_visible():
    from tools.blue_sustained import segments

    ns = 10**9
    data = {"/odometry/filtered": [[t*ns] for t in (10, 11, 12, 14)],
            "/uas1/mavlink_source": [[0, 30, 9999, 10*ns], [0, 105, 0, 10*ns],
                                     [0, 31, 11990, 12*ns]]}
    assert segments(data, 10, 5, 2) == [
        dict(start_s=10, duration_s=2, ekf_hz=1., median_offset_ms=1.),
        dict(start_s=12, duration_s=2, ekf_hz=.5, median_offset_ms=10.),
        dict(start_s=14, duration_s=1, ekf_hz=1., median_offset_ms=None)]


def test_signed_pulses_require_observed_motion_and_pwm():
    from tools.blue_sustained import responses

    data = {k: [] for k in ("/dvl/velocity", "/mavros/imu/data", "/mavros/rc/out")}
    assert not any(r["passed"] for r in responses(data))
    data["/dvl/velocity"] = [[18_500_000_000, "base_link", [.3, .0, .0]]]
    assert not responses(data)[0]["passed"]
    data["/mavros/rc/out"] = [[18_500_000_000, "", [1600] * 6]]
    assert responses(data)[0]["passed"]
    data["/dvl/velocity"][0][2][0] = -.3
    assert not responses(data)[0]["passed"]


def test_missing_filter_and_no_motion_do_not_pass_integrity():
    from tools.blue_sustained import integrity

    case = dict(publishers={}, ekf_subscriptions=None, static_children={}, fused_stamps=None,
                interruption=None, depth=dict(paired=0, pressure_count=0, depth_count=0),
                topics={"/clock": dict(span_s=0., zero=1, duplicate=0, backward=0)}, window_s=120,
                clock={"continuous": False}, ping_gaps=0, unmatched_twists=0, bottom_lock={"invalid_twists": 0},
                invalid_odometry=0, full_covariance_checked=0, odometry_count=0,
                stimulus={"inactive_windows": 12}, responses=[], last_pwm=None, last_state=None)
    assert not any(integrity(case).values())


def test_matching_uses_the_same_fcu_interval_on_both_sides():
    from tools.blue_sustained import window_stamps

    packets = [[100, 30, 14000, 13_990_000_000], [200, 30, 134000, 133_980_000_000]]
    imu = [[14_000_000_000], [140_754_000_000]]
    r = window_stamps(imu, packets, 14_000_000_000, 134_000_000_000)
    assert r["source_count"] == 1 and r["unmatched_fused"] == r["unmatched_source"] == 0
    r = window_stamps(imu, [], 14_000_000_000, 134_000_000_000)
    assert r["source_count"] == 0 and r["unmatched_fused"] is None
