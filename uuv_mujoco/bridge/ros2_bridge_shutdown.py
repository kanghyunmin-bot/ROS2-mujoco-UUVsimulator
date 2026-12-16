"""Shutdown public API helper for Ros2Bridge."""

from __future__ import annotations

from .ros2_bridge_shutdown_steps import (
    destroy_ros_node,
    remove_executor_node,
    shutdown_executor,
    shutdown_ros_context,
    shutdown_sitl_transport,
    close_dvl_device_emulator,
    close_stereo_image_renderers,
    stop_ros_spin_thread,
    stop_sitl_poll_thread,
)


def shutdown(self) -> None:
    native = getattr(self, "native_sensors", None)
    worker = getattr(self, "_dvl_worker", None)
    try:
        phases = getattr(self, "_observation_phases", None)
        if phases is not None:
            self._observation_phases = None
            phases.drain()
        if worker is not None:
            self._dvl_worker = None
            worker.close()
    finally:
        try:
            if native is not None:
                self.native_sensors = None
                native.close()
        finally:
            _close_transports(self)


def _close_transports(self):
    close_stereo_image_renderers(self)
    close_dvl_device_emulator(self)
    stop_ros_spin_thread(self)
    stop_sitl_poll_thread(self)
    shutdown_sitl_transport(self)
    if getattr(self, '_plant_link', None) is not None:
        self._plant_link.close()
    if not self._enable_ros:
        return
    remove_executor_node(self)
    shutdown_executor(self)
    destroy_ros_node(self)
    shutdown_ros_context(self)


__all__ = ["shutdown"]
