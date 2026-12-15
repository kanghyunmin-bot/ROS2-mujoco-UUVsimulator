"""Pure mounting checks plus message tests when the optional ROS 2 overlay is sourced."""

import json
import math

import numpy as np
import pytest

from ros2.zenoh_adapter import _body_rotation, _messages


@pytest.fixture
def aligned(monkeypatch):
    for axis in ("ROLL", "PITCH", "YAW"):
        monkeypatch.delenv("ROS2_UUV_DVL_FRAME_" + axis + "_DEG", raising=False)
    return _body_rotation()


def test_dvl_axes_and_nonzero_mount(aligned, monkeypatch):
    np.testing.assert_allclose(aligned @ [1, 2, 3], [1, -2, -3])
    monkeypatch.setenv("ROS2_UUV_DVL_FRAME_YAW_DEG", "10")
    a = math.radians(10)
    np.testing.assert_allclose(_body_rotation() @ [math.cos(a), math.sin(a), 0],
                               [1, 0, 0], atol=1.e-12)


def test_clock_battery_and_unavailable_soc(aligned):
    pytest.importorskip("rosgraph_msgs.msg")
    p = dict(sim_ns=1_234_567_891, valid=True, voltage_v=14.8, current_a=5., soc_fraction=None)
    stamp = dict(_messages("clock", p, aligned))["/clock"].clock
    msg = dict(_messages("battery", p, aligned))["/battery"]
    assert (stamp.sec, stamp.nanosec) == (1, 234567891)
    assert msg.header.stamp == stamp and msg.current == -5 and math.isnan(msg.percentage)
    p.update(soc_fraction=0.5, capacity_ah=12.0)
    full = dict(_messages("battery", p, aligned))["/battery"]
    assert full.capacity == 12.0 and full.charge == 6.0 and math.isnan(full.temperature)
    p.update(valid=False, voltage_v=None, current_a=None)
    msg = dict(_messages("battery", p, aligned))["/battery"]
    assert not msg.present and math.isnan(msg.voltage) and math.isnan(msg.current)


def test_sensor_stamps_and_lost_bottom_lock(aligned):
    pytest.importorskip("rosgraph_msgs.msg")
    p = dict(capture_s=1.125, arrival_s=1.2, valid=True, altitude_m=4., velocity_frd_m_s=[1, 2, 3])
    samples = dict(_messages("dvl", p, aligned))
    v = samples["/dvl/velocity"].twist.linear
    assert (v.x, v.y, v.z) == (1, -2, -3)
    assert samples["/dvl/altitude"].header.stamp.nanosec == 125000000
    assert not list(_messages("dvl", dict(p, valid=False), aligned))
    p.update(gyro_rad_s=[1, 2, 3], accel_m_s2=[4, 5, 6])
    msg = dict(_messages("imu", p, aligned))["/imu/data"]
    assert msg.header.stamp.nanosec == 125000000 and msg.header.frame_id == "imu_link"
    assert msg.orientation_covariance[0] == -1 and msg.linear_acceleration.z == 6


def test_adapter_has_no_command_or_truth_output(aligned):
    pytest.importorskip("rosgraph_msgs.msg")
    p = dict(capture_s=2., angle_grad=3, profile=[4, 5], seq=6, truth=123)
    echo = dict(_messages("ping360", p, aligned))["/uuv/ping360/echo"]
    assert "truth" not in json.loads(echo.data)
    with pytest.raises(ValueError):
        list(_messages("dvl", [], aligned))
    assert not list(_messages("bar30", {"pressure_pa": math.nan}, aligned))
    for key in ("manual", "cmd", "pose", "ground_truth"):
        assert not list(_messages(key, p, aligned))


def test_package_pressure_is_opt_in_and_uses_capture_time(aligned):
    pytest.importorskip("rosgraph_msgs.msg")
    packet = dict(pressure_pa=109832.125, capture_s=1.25, arrival_s=1.36)
    assert list(dict(_messages("bar30", packet, aligned))) == ["/bar30/pressure_pa"]
    out = dict(_messages("bar30", packet, aligned, package_pressure=True))
    msg = out["/bar30/fluid_pressure"]
    assert msg.fluid_pressure == packet["pressure_pa"] == out["/bar30/pressure_pa"].data
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (1, 250000000)
    assert msg.header.frame_id == "bar30_link"
    for wrong in [0., -1., math.nan, math.inf]:
        data = dict(packet, pressure_pa=wrong)
        assert "/bar30/fluid_pressure" not in dict(_messages("bar30", data, aligned, package_pressure=True))
    for stamp in [0., -0.5]:
        data = dict(packet, capture_s=stamp)
        assert "/bar30/fluid_pressure" not in dict(_messages("bar30", data, aligned, package_pressure=True))
