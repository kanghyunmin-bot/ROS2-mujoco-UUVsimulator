"""Check sensor pairing and loss-of-input evidence without a ROS installation."""
import pytest

from tools.blue_package_report import interruption, paired_depth, report, timing


def test_pressure_reference_cancels_but_stamp_and_sign_must_match():
    pressure = [[1, "bar30_link", 100000], [2, "bar30_link", 109806.65]]
    depth = [[1, "odom", 2.0], [2, "odom", 1.0]]
    assert paired_depth(pressure, depth)["max_error_m"] < 1e-12
    depth[-1][2] = 3.
    assert paired_depth(pressure, depth)["max_error_m"] == pytest.approx(2.)
    depth[-1][0] = 3
    assert paired_depth(pressure, depth)["paired"] == 1


def test_rates_do_not_hide_timing_anomalies():
    result = timing([[0], [100000000], [100000000], [90000000], [200000000]], 0)
    assert result["zero"] == result["duplicate"] == result["backward"] == 1
    assert result["hz"] is None


def test_manual_recovery_does_not_count_as_automatic_stop():
    moving, idle = [1600] * 6, [1500] * 6
    rc = [[1_000_000_000, moving], [6_000_000_000, idle]]
    pwm = [[1_100_000_000, "", moving], [5_000_000_000, "", moving], [6_000_000_000, "", idle]]
    states = [[1_000_000_000, "", True, True], [6_000_000_000, "", True, False]]
    result = interruption(rc, pwm, states)
    assert result["neutral_s"] is None and result["disarmed_s"] is None
    pwm.insert(1, [3_900_000_000, "", idle])
    assert interruption(rc, pwm, states)["neutral_s"] is None
    pwm[-2][-1] = idle
    states.insert(1, [4_000_000_000, "", True, False])
    assert interruption(rc, pwm, states)["neutral_s"] == pytest.approx(2.9)
    assert interruption(rc, pwm, states)["disarmed_s"] == 3.
    assert interruption([], pwm, states) is None


def test_legacy_diagonal_observations_do_not_count_as_complete_covariance_checks():
    topics = ("/clock", "/dvl/data", "/dvl/twist", "/bar30/fluid_pressure", "/depth/pose",
              "/mavros/imu/data", "/odometry/filtered", "/mavros/state", "/mavros/rc/out", "/mavros/rc/override")
    data = {topic: [] for topic in topics}
    data["/clock"] = [[1]]
    legacy = [1, "odom", [0.] * 3, [0.] * 3, "base_link", [0., 0., 0., 1.], [1.] * 6, [1.] * 6, [0.] * 3]
    data["/odometry/filtered"] = [legacy, [2, *legacy[1:], True], [3, *legacy[1:], False]]
    result = report(dict(data=data, publishers={topic: [] for topic in topics}, ekf=[]), 0.)
    assert result["topics"]["/odometry/filtered"]["count"] == 3
    assert result["full_covariance_checked"] == 2
    assert result["invalid_odometry"] == 1
