"""Shared sensor and local SITL lifecycle. ROS graph setup is owned by the adapter."""

from __future__ import annotations

from typing import Callable

import mujoco

from sim.controller import Controller

from . import (
    ros2_bridge_servo_api as servo,
    ros2_sitl_poll_thread,
    ros2_sitl_sensor_feed,
    ros2_state_estimation,
    ros2_stereo_image,
)
from .ros2_bridge_publish import publish as publish_measurements
from .ros2_bridge_shutdown import shutdown as shutdown_runtime
from .ros2_bridge_sitl_poll import poll_sitl_servo_if_enabled
from .ros2_mujoco_model import sensor_slice
from .ros2_runtime_env import env_to_clamped_float, ros_imu_accel_surface
from .sensor_runtime_setup import initialize_sensor_runtime


class SensorRuntime:
    """Advance the same sensor models for standalone, replay, SITL and ROS 2.

    The historical ros2_* helpers below contain the shared kinematics and
    transport code. This class never opens an executor, node or ROS publisher.
    """

    controller: Controller | None = None

    def __init__(
        self,
        model: mujoco.MjModel,
        command_callback: Callable[[float, float, float, float], None],
        cmd_limit: float = 15.0,
        *,
        sensor_hz: float = 50.0,
        enable_sitl: bool = False,
        sitl_ip: str = "127.0.0.1",
        sitl_port: int = 9002,
        sitl_send_port: int = 9003,
        sitl_mavlink_endpoint: str = "",
        sitl_mavlink_servo_hz: float = 20.0,
        sitl_mavlink_target_sysid: int = 0,
        sitl_mavlink_target_compid: int = 0,
        sitl_mavlink_source_sysid: int = 255,
        sitl_mavlink_source_compid: int = 190,
        enable_ping360: bool = True,
        ping360_config_path: str = "",
        ping360_overrides: dict | None = None,
    ) -> None:
        init = dict(locals())
        init.pop("self")
        initialize_sensor_runtime(self, init)

    def set_sitl_servo_handler(self, callback: Callable[[list[int]], None] | None) -> None:
        """Connect the plant directly without a ROS telemetry mirror."""
        if self.controller is not None:
            self._controller_observer = callback
        elif self._sitl_transport is not None:
            self._sitl_transport.set_servo_handler(callback)

    _env_to_clamped_float = env_to_clamped_float
    _ros_imu_accel_surface = ros_imu_accel_surface
    _sensor_slice = staticmethod(sensor_slice)
    spin_once = poll_sitl_servo_if_enabled
    publish = publish_measurements
    shutdown = shutdown_runtime
    set_replay_rcout_handler = servo.set_replay_rcout_handler
    sitl_vehicle_armed = servo.sitl_vehicle_armed
    sitl_vehicle_mode = servo.sitl_vehicle_mode
    force_next_publish = servo.force_next_publish
    reset_odometry = servo.reset_odometry
    _start_sitl_poll_thread = ros2_sitl_poll_thread.start_sitl_poll_thread
    _sitl_poll_loop = ros2_sitl_poll_thread.sitl_poll_loop
    _stop_sitl_poll_thread = ros2_sitl_poll_thread.stop_sitl_poll_thread
    _sitl_poll_thread_active = ros2_sitl_poll_thread.sitl_poll_thread_active
    set_sitl_initial_depth_hold_active = (
        ros2_state_estimation.set_sitl_initial_depth_hold_active
    )
    _sitl_vertical_feedback_zero_reason = (
        ros2_state_estimation._sitl_vertical_feedback_zero_reason
    )
    _log_sitl_vertical_feedback_zero = ros2_state_estimation._log_sitl_vertical_feedback_zero
    _estimate_base_accel_enu = ros2_state_estimation._estimate_base_accel_enu
    _estimate_vertical_truth = ros2_state_estimation._estimate_vertical_truth
    _estimate_bar30_pressure_pa = ros2_state_estimation._estimate_bar30_pressure_pa
    _site_world_pos_enu = ros2_state_estimation._site_world_pos_enu
    _body_cvel_world_linear_velocity_enu = (
        ros2_state_estimation._body_cvel_world_linear_velocity_enu
    )
    _object_world_linear_velocity_enu = (
        ros2_state_estimation._object_world_linear_velocity_enu
    )
    _estimate_sitl_vertical = ros2_state_estimation._estimate_sitl_vertical
    _imu_vectors_in_body = ros2_state_estimation._imu_vectors_in_body
    _specific_force_body = ros2_state_estimation._specific_force_body
    _dvl_velocity_body = ros2_state_estimation._dvl_velocity_body
    _build_and_send_sitl_sensor_snapshot = (
        ros2_sitl_sensor_feed.build_and_send_sitl_sensor_snapshot
    )
    render_camera_rgb = ros2_stereo_image.render_camera_rgb
    can_share_camera_renderer = ros2_stereo_image.can_share_camera_renderer
    _close_stereo_image_renderers = ros2_stereo_image.close_stereo_image_renderers
