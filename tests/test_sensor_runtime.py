"""Regression tests for the shared runtime and the optional ROS 2 adapter."""

from pathlib import Path
import sys
from unittest.mock import Mock

import mujoco
import pytest

import run_uuv_mujoco
from bridge.sensor_runtime import SensorRuntime
from sim.runtime.ros_bridge_launcher import create_ros_bridge_or_exit

SCENE = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"


@pytest.fixture
def model():
    return mujoco.MjModel.from_xml_path(str(SCENE))


def launch(model, *options):
    args = run_uuv_mujoco.build_parser().parse_args(list(options))
    return create_ros_bridge_or_exit(
        args=args, model=model, command_callback=lambda *args: None, cmd_limit=15.,
    )


@pytest.mark.parametrize("sitl", [False, True])
def test_native_runtime_avoids_ros_adapter_and_model_description(model, monkeypatch, sitl):
    from bridge import ros2_sitl_transport_setup, zenoh_sensors
    from bridge.zenoh_sensors import measurements

    for name in ("rclpy", "sensor_msgs", "mavros_msgs", "bridge.ros2_bridge",
                 "bridge.ros2_bridge_imports", "bridge.ros2_bridge_init"):
        monkeypatch.setitem(sys.modules, name, None)
    monkeypatch.setenv("UUV_ROBOT_DESCRIPTION_FILE", "/missing/unused.urdf")
    monkeypatch.setenv("ROS2_UUV_DEDICATED_SITL_POLL_THREAD", "0")
    transport, sender = Mock(), Mock()
    monkeypatch.setattr(ros2_sitl_transport_setup, "create_sitl_transport_if_enabled",
                        Mock(return_value=transport if sitl else None))
    monkeypatch.setattr(zenoh_sensors, "SensorPublisher", Mock(return_value=sender))
    runtime = launch(model, "--sitl" if sitl else "--zenoh")
    try:
        assert type(runtime) is SensorRuntime
        assert not hasattr(runtime, "_init_ros")
        assert not hasattr(runtime, "_apply_mavros_setpoint")
        assert not hasattr(runtime, "_publisher_demand")
        runtime.spin_once()
        runtime.force_next_publish()
        if sitl:
            transport.poll_servo.assert_called_once_with()
            command = Mock()
            runtime.set_sitl_servo_handler(command)
            transport.set_servo_handler.assert_called_once_with(command)
            transport.set_servo_telemetry_handler.assert_not_called()
        else:
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            packets = []
            sender.publish.side_effect = lambda owner, state, *_: packets.extend(measurements(owner, state))
            for i in range(51):
                data.time = i * .01
                runtime.publish(data)
            assert {"imu", "bar30", "dvl"} <= {name for name, _ in packets}
    finally:
        runtime.shutdown()
    if sitl:
        transport.shutdown.assert_called_once_with()
    else:
        sender.close.assert_called_once_with()


def test_ros_launch_attaches_adapter_to_shared_sensor_runtime(model, monkeypatch):
    from bridge.ros2_bridge import Ros2Bridge

    init = Mock()
    monkeypatch.setattr(Ros2Bridge, "_init_ros", init)
    runtime = launch(model, "--ros2")
    try:
        assert isinstance(runtime, SensorRuntime)
        assert isinstance(runtime, Ros2Bridge)
        init.assert_called_once_with()
        assert runtime._publisher_demand is not None
        assert callable(runtime._apply_mavros_setpoint)
    finally:
        runtime.shutdown()
