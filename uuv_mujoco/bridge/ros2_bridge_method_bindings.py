"""Method binding table for the Ros2Bridge compatibility surface."""

from __future__ import annotations

from typing import Any

from . import (
    ros2_bridge_commands,
    ros2_bridge_init,
    ros2_bridge_public_api,
    ros2_bridge_runtime_methods,
    ros2_ping360_config,
    ros2_state_estimation,
    ros2_publish_runtime,
)


def bind_ros2_bridge_methods(cls: type[Any]) -> None:
    """Attach split-module implementations to the historical Ros2Bridge API."""

    cls._init_ros = ros2_bridge_init.init_ros_runtime

    cls._env_to_rate_hz = ros2_bridge_runtime_methods.env_to_rate_hz
    cls._is_ros_context_shutdown_error = ros2_bridge_runtime_methods.is_ros_context_shutdown_error
    cls._safe_publish = ros2_bridge_runtime_methods.safe_publish
    cls._start_ros_spin_thread = ros2_bridge_runtime_methods.start_ros_spin_thread
    cls._ros_spin_loop = ros2_bridge_runtime_methods.ros_spin_loop
    cls._ros_topic_due = ros2_bridge_runtime_methods.ros_topic_due

    cls._build_mavros_state = ros2_bridge_runtime_methods.build_mavros_state
    cls._load_robot_description_text = ros2_bridge_runtime_methods.load_robot_description_text
    cls._publish_static_context = ros2_bridge_runtime_methods.publish_static_context

    cls._on_ping360_config = ros2_ping360_config.on_ping360_config

    cls._apply_cmd_deadband = ros2_bridge_commands._apply_cmd_deadband
    cls._handle_normalized_cmd = ros2_bridge_commands._handle_normalized_cmd
    cls._clear_cmd = ros2_bridge_commands._clear_cmd
    cls._on_cmd_vel_stamped = ros2_bridge_commands._on_cmd_vel_stamped
    cls._on_mavros_manual_control = ros2_bridge_commands._on_mavros_manual_control
    cls._on_mavros_rc_override = ros2_bridge_commands._on_mavros_rc_override
    cls._handle_replay_rcout_channels = ros2_bridge_commands._handle_replay_rcout_channels
    cls._on_replay_rcout_override = ros2_bridge_commands._on_replay_rcout_override
    cls._on_sitl_servo_output_for_ros = ros2_bridge_commands._on_sitl_servo_output_for_ros
    cls._apply_mavros_setpoint = ros2_state_estimation._apply_mavros_setpoint
    cls._on_mavros_setpoint = ros2_bridge_commands._on_mavros_setpoint
    cls._parse_command_bool = staticmethod(ros2_bridge_commands._parse_command_bool)
    cls._parse_command_override_payload = staticmethod(ros2_bridge_commands._parse_command_override_payload)
    cls._forward_arm_request = ros2_bridge_commands._forward_arm_request
    cls._forward_mode_request = ros2_bridge_commands._forward_mode_request
    cls._on_sitl_command_override = ros2_bridge_commands._on_sitl_command_override
    cls._on_mavros_cmd_arming = ros2_bridge_commands._on_mavros_cmd_arming
    cls._on_mavros_set_mode = ros2_bridge_commands._on_mavros_set_mode
    cls._on_mavros_command_long = ros2_bridge_commands._on_mavros_command_long

    cls._flush_ros_publish_jobs = ros2_publish_runtime.flush_ros_publish_jobs
    cls.set_sitl_servo_handler = ros2_bridge_public_api.set_sitl_servo_handler
    cls.spin_once = ros2_bridge_public_api.spin_once


__all__ = ["bind_ros2_bridge_methods"]
