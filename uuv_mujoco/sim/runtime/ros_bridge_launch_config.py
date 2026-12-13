"""Argument-to-constructor mapping for the ROS2/SITL bridge."""

from __future__ import annotations

from typing import Any, Callable


def sensor_tick_hz(args) -> float:
    """Align both scheduling gates with the native 50 Hz IMU and 10 Hz pressure/DVL clocks."""
    return 100.0 if getattr(args, "zenoh", False) else float(args.ros2_sensor_hz)


def ping360_overrides_from_args(args) -> dict[str, Any]:
    return {
        "requested_range_m": args.ping360_range_m,
        "num_steps": args.ping360_num_steps,
        "interface_mode": args.ping360_interface,
        "gain_setting": args.ping360_gain,
    }


def sensor_runtime_kwargs_from_args(
    *,
    args,
    model: Any,
    command_callback: Callable[[float, float, float, float], None],
    cmd_limit: float,
) -> dict[str, Any]:
    """Common sensor and SITL inputs; no ROS launch surface is needed."""
    return {
        "model": model,
        "command_callback": command_callback,
        "cmd_limit": cmd_limit,
        "sensor_hz": sensor_tick_hz(args),
        "enable_sitl": args.sitl,
        "sitl_ip": args.sitl_ip,
        "sitl_port": args.sitl_port,
        "sitl_send_port": args.sitl_send_port,
        "sitl_mavlink_endpoint": str(args.sitl_mavlink_endpoint),
        "sitl_mavlink_servo_hz": float(args.sitl_mavlink_servo_hz),
        "sitl_mavlink_target_sysid": int(args.sitl_mavlink_target_sysid),
        "sitl_mavlink_target_compid": int(args.sitl_mavlink_target_compid),
        "sitl_mavlink_source_sysid": int(args.sitl_mavlink_source_sysid),
        "sitl_mavlink_source_compid": int(args.sitl_mavlink_source_compid),
        "enable_ping360": not args.no_ping360,
        "ping360_config_path": args.ping360_config,
        "ping360_overrides": ping360_overrides_from_args(args),
    }


def ros_bridge_kwargs_from_args(
    *,
    args,
    model: Any,
    command_callback: Callable[[float, float, float, float], None],
    cmd_limit: float,
) -> dict[str, Any]:
    return {
        **sensor_runtime_kwargs_from_args(
            args=args, model=model, command_callback=command_callback, cmd_limit=cmd_limit,
        ),
        "publish_images": args.ros2_images,
        "image_width": args.ros2_image_width,
        "image_height": args.ros2_image_height,
        "image_hz": args.ros2_image_hz,
        "camera_calib_left": args.ros2_camera_calib_left,
        "camera_calib_right": args.ros2_camera_calib_right,
        "enable_ros": bool(args.ros2),
        "enable_mavros_surface": bool(args.ros2 and getattr(args, "ros2_mavros_compat", False)),
        "real_pkg_compat": bool(args.ros2_real_pkg_compat),
        "unsafe_legacy_ground_truth_odometry_filtered": bool(
            getattr(args, "unsafe_legacy_ground_truth_odometry_filtered", False)
        ),
        # Strict SITL keeps external MAVROS for the FCU command/state/local
        # position surface, but the bridge must own the three raw sensor
        # topics so modeled capture/transport timing is not flattened into
        # the 400 Hz JSON plant cadence.
        "strict_sitl_sensor_transport": bool(
            args.ros2 and args.sitl and args.ros2_real_pkg_compat
        ),
    }


__all__ = [
    "sensor_tick_hz", "ping360_overrides_from_args",
    "sensor_runtime_kwargs_from_args", "ros_bridge_kwargs_from_args",
]
