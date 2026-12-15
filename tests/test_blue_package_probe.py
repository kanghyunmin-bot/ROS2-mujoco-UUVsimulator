"""The passive probe retains ROS data and exposes startup timestamp anomalies."""
from array import array
import json
from types import SimpleNamespace as Obj

import pytest

from ros2.blue_package_probe import message_rows, stamp_ns


def stamped(sec, nsec, frame="base_link"):
    return Obj(stamp=Obj(sec=sec, nanosec=nsec), frame_id=frame)


def vec(x=1, y=2, z=3):
    return Obj(x=x, y=y, z=z)


def test_clock_zero_and_duplicate_are_retained():
    msg = Obj(clock=Obj(sec=0, nanosec=0))
    assert message_rows("/clock", msg) == [[0]]
    assert message_rows("/clock", msg) == [[0]]
    assert stamp_ns(Obj(sec=9, nanosec=123)) == 9_000_000_123


def test_uint16_commands_are_json_serializable_and_annotated_by_clock():
    msg = Obj(channels=array("H", [1500, 65535, 1100]))
    assert json.dumps(message_rows("/mavros/rc/override", msg, 200)) == "[[200, [1500, 65535, 1100]]]"
    msg.header = stamped(0, 1, "fcu")
    assert message_rows("/mavros/rc/out", msg) == [[1, "fcu", [1500, 65535, 1100]]]


def test_sensor_and_fused_imu_message_layout():
    header = stamped(1, 3, "dvl_link")
    dvl = Obj(header=header, velocity=vec(), velocity_valid=True, altitude=2.5, fom=.01)
    assert message_rows("/dvl/data", dvl) == [[1_000_000_003, "dvl_link", [1., 2., 3.], True, 2.5, .01]]
    imu = Obj(header=header, angular_velocity=vec(), orientation=Obj(x=0, y=0, z=0, w=1),
              orientation_covariance=list(range(9)))
    assert message_rows("/mavros/imu/data", imu) == [[1_000_000_003, "dvl_link", [1., 2., 3.],
                                                       [0., 0., 0., 1.], [0., 4., 8.]]]


def test_transform_and_invalid_topic():
    transform = Obj(header=Obj(frame_id="base_link"), child_frame_id="dvl_link",
                    transform=Obj(translation=vec(0, 0, -.15), rotation=Obj(x=1, y=0, z=0, w=0)))
    assert message_rows("/tf_static", Obj(transforms=[transform])) == [
        ["base_link", "dvl_link", [0., 0., -.15], [1., 0., 0., 0.]]]
    with pytest.raises(ValueError, match="Unknown topic"):
        message_rows("/unknown", Obj(header=stamped(1, 0)))


def test_off_diagonal_covariance_failure_is_visible():
    pose = Obj(position=vec(), orientation=Obj(x=0, y=0, z=0, w=1))
    twist = Obj(linear=vec(), angular=vec())
    msg = Obj(header=stamped(1, 0, "odom"), child_frame_id="base_link",
              pose=Obj(pose=pose, covariance=[0.] * 36),
              twist=Obj(twist=twist, covariance=[0.] * 36))
    good, = message_rows("/odometry/filtered", msg)
    assert good[9] is True
    msg.twist.covariance[3] = float("nan")
    bad, = message_rows("/odometry/filtered", msg)
    assert bad[:9] == good[:9] and bad[9] is False
