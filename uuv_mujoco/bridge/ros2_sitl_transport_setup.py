"""SITL transport construction helpers for Ros2Bridge."""

from __future__ import annotations

import os
from typing import Any

from .sitl_env import env_flag, env_to_float, env_to_int
from .sitl_transport import SitlTransport


def create_sitl_transport_if_enabled(
    bridge: Any,
    *,
    enable_sitl: bool,
    sitl_ip: str,
    sitl_port: int,
    sitl_send_port: int,
    sitl_mavlink_endpoint: str,
    sitl_mavlink_servo_hz: float,
    sitl_mavlink_target_sysid: int,
    sitl_mavlink_target_compid: int,
    sitl_mavlink_source_sysid: int,
    sitl_mavlink_source_compid: int,
) -> Any | None:
    """Create the optional MuJoCo <-> ArduSub SITL transport."""

    bridge._sitl_cmd_vel_warned = False
    bridge._sitl_prev_vel_sim_t = None
    bridge._sitl_prev_vel_enu = None
    mode = os.environ.get("UUV_CONTROLLER", "inline")
    if mode not in ("inline", "process"):
        raise ValueError("UUV_CONTROLLER must be inline or process")
    if mode == "process" and (not enable_sitl or not bridge._use_rigid_sensors
                              or os.environ.get("UUV_SCHEDULE") not in ("phased", "balanced")):
        raise ValueError("Controller process requires native phased or balanced SITL")
    if not enable_sitl:
        return None
    config = dict(
        sitl_ip=sitl_ip,
        sitl_port=int(sitl_port),
        sitl_send_port=int(sitl_send_port),
        sitl_mavlink_endpoint=sitl_mavlink_endpoint,
        sitl_mavlink_servo_hz=float(sitl_mavlink_servo_hz),
        sitl_mavlink_target_sysid=int(sitl_mavlink_target_sysid),
        sitl_mavlink_target_compid=int(sitl_mavlink_target_compid),
        sitl_mavlink_source_sysid=int(sitl_mavlink_source_sysid),
        sitl_mavlink_source_compid=int(sitl_mavlink_source_compid),
        enu_to_ned=bridge._enu_to_ned,
        surface_pressure_pa=bridge._bar30_surface_pressure_pa,
        water_density=bridge._bar30_water_density,
        gravity=bridge._bar30_gravity,
        home_alt_m=bridge._sitl_home_alt_m,
        rangefinder_max_m=float(env_to_float("ROS2_UUV_SITL_RANGEFINDER_MAX_M", 30.0)),
        command_debug=bool(env_to_int("ROS2_UUV_SITL_CMD_DEBUG", 0)),
        truth_extnav_allowed=(
            not bridge._real_pkg_compat
            or env_flag("ROS2_UUV_ALLOW_TRUTH_EXTNAV_IN_REAL_PKG_COMPAT", False)
        ),
    )
    if mode == "process":
        from .ardusub_controller import ArduSubController
        bridge.controller = ArduSubController(config, bridge._sitl_poll_thread_hz)
        return bridge.controller
    return SitlTransport(model=bridge.model, **config)


__all__ = ["create_sitl_transport_if_enabled"]
