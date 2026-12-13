"""Static context and robot description helpers for Ros2Bridge."""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

from .ros2_mujoco_model import sensor_slice


def sensor_slice_method(model, sensor_ids: dict, name: str, data) -> np.ndarray | None:
    return sensor_slice(model, sensor_ids, name, data)


def load_robot_description_text(self) -> str:
    """Use a caller-supplied URDF or the simple generic visualization."""
    path = os.environ.get("UUV_ROBOT_DESCRIPTION_FILE")
    if not path:
        return _fallback_robot_description()
    return Path(path).expanduser().read_text(encoding="utf-8")


def publish_static_context(self, stamp, sim_t: float) -> bool:
    if self._static_context_publisher is None:
        return True
    return self._static_context_publisher.publish(stamp, sim_t)


def _fallback_robot_description() -> str:
    return (
        '<robot name="uuv_sim">'
        '<link name="auv_link"><visual><geometry><box size="0.7 0.5 0.3" /></geometry>'
        '<material name="fallback"><color rgba="0.5 0.5 0.5 1.0" /></material>'
        "</visual></link></robot>"
    )


__all__ = ["load_robot_description_text", "publish_static_context", "sensor_slice_method"]
