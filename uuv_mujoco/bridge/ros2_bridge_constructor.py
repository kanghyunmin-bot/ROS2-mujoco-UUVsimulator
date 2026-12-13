"""ROS 2 adapter startup, separate from sensor and SITL construction."""

from __future__ import annotations

from typing import Any

from .ros2_bridge_init import configure_ros_runtime_state
from .sensor_runtime_setup import initialize_sensor_runtime


def _attach_ros(bridge: Any) -> None:
    configure_ros_runtime_state(bridge)
    if bridge._enable_ros:
        bridge._init_ros()


def initialize_ros2_bridge(bridge: Any, init: dict[str, Any]) -> None:
    """Preserve the legacy constructor and unwind both layers on setup failure."""
    initialize_sensor_runtime(bridge, init, attach=_attach_ros)
