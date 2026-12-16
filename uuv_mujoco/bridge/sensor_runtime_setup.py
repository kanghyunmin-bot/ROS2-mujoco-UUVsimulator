"""Initialize sensor resources and optionally attach a middleware adapter."""

from __future__ import annotations

from typing import Any, Callable

from . import (
    ros2_bridge_runtime_setup,
    ros2_bridge_sensor_setup,
    ros2_sitl_transport_setup,
)
from .free_joint_input import FreeJointInput
from .ros2_bridge_shutdown_guard import run_shutdown_step
from .ros2_bridge_shutdown_steps import (
    close_dvl_device_emulator,
    close_stereo_image_renderers,
    destroy_ros_node,
    remove_executor_node,
    shutdown_executor,
    shutdown_ros_context,
    shutdown_sitl_transport,
    stop_ros_spin_thread,
    stop_sitl_poll_thread,
)


def initialize_sensor_runtime(
    bridge: Any, init: dict[str, Any], *, attach: Callable[[Any], None] | None = None
) -> None:
    """Start sensors and transport before attaching optional ROS resources."""

    try:
        ros2_bridge_runtime_setup.configure_bridge_runtime_state(
            bridge,
            model=init["model"],
            command_callback=init["command_callback"],
            cmd_limit=init["cmd_limit"],
            publish_images=init.get("publish_images", False),
            image_width=init.get("image_width", 1280),
            image_height=init.get("image_height", 720),
            sensor_hz=init["sensor_hz"],
            image_hz=init.get("image_hz", 30.0),
            camera_calib_left=init.get("camera_calib_left", ""),
            camera_calib_right=init.get("camera_calib_right", ""),
            enable_sitl=init["enable_sitl"],
            enable_ros=init.get("enable_ros", False),
            enable_mavros_surface=init.get("enable_mavros_surface", False),
            real_pkg_compat=init.get("real_pkg_compat", False),
            unsafe_legacy_ground_truth_odometry_filtered=init.get(
                "unsafe_legacy_ground_truth_odometry_filtered",
                False,
            ),
            strict_sitl_sensor_transport=init.get(
                "strict_sitl_sensor_transport"
            ),
        )
        ros2_bridge_runtime_setup.configure_command_runtime_state(bridge)
        bridge._use_rigid_sensors = attach is None
        ros2_bridge_runtime_setup.configure_bridge_contracts(bridge, ros_adapter=attach is not None)
        ros2_bridge_sensor_setup.configure_mujoco_sensor_runtime(
            bridge,
            enable_ping360=init["enable_ping360"],
            ping360_config_path=init["ping360_config_path"],
            ping360_overrides=init["ping360_overrides"],
        )

        if attach is None:
            bridge.sensor_input = FreeJointInput(bridge)
        bridge._sitl_transport = (
            ros2_sitl_transport_setup.create_sitl_transport_if_enabled(
                bridge,
                enable_sitl=bridge.enable_sitl,
                sitl_ip=init["sitl_ip"],
                sitl_port=int(init["sitl_port"]),
                sitl_send_port=int(init["sitl_send_port"]),
                sitl_mavlink_endpoint=init["sitl_mavlink_endpoint"],
                sitl_mavlink_servo_hz=float(init["sitl_mavlink_servo_hz"]),
                sitl_mavlink_target_sysid=int(init["sitl_mavlink_target_sysid"]),
                sitl_mavlink_target_compid=int(init["sitl_mavlink_target_compid"]),
                sitl_mavlink_source_sysid=int(init["sitl_mavlink_source_sysid"]),
                sitl_mavlink_source_compid=int(init["sitl_mavlink_source_compid"]),
            )
        )
        if getattr(bridge, "controller", None) is None:
            bridge._start_sitl_poll_thread()

        if attach is not None:
            attach(bridge)
    except Exception:
        _rollback_partial_initialization(bridge)
        raise


def _rollback_partial_initialization(bridge: Any) -> None:
    """Best-effort cleanup for every resource a partial constructor can own."""

    for step in (
        close_stereo_image_renderers,
        close_dvl_device_emulator,
        stop_ros_spin_thread,
        stop_sitl_poll_thread,
        shutdown_sitl_transport,
        remove_executor_node,
        shutdown_executor,
        destroy_ros_node,
        shutdown_ros_context,
    ):
        run_shutdown_step(step, bridge)


__all__ = ["initialize_sensor_runtime"]
