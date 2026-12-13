"""Timestamp acquisition for Ros2Bridge publish path."""

from __future__ import annotations

from .simulation_clock import SimulationClock, to_nanoseconds


def stamp_from_seconds_like(stamp, time_s: float):
    """Return a ROS Time-shaped value for a reference-clock timestamp."""

    total_nanoseconds = to_nanoseconds(time_s)
    capture_stamp = type(stamp)()
    capture_stamp.sec = total_nanoseconds // 1_000_000_000
    capture_stamp.nanosec = total_nanoseconds % 1_000_000_000
    return capture_stamp


def acquire_ros_stamp(self, clock: SimulationClock):
    """Publish the current physics clock without waiting for a ROS subscription."""
    try:
        total_nanoseconds = clock.sim_ns
        clock_msg = self.Clock()
        clock_msg.clock.sec = total_nanoseconds // 1_000_000_000
        clock_msg.clock.nanosec = total_nanoseconds % 1_000_000_000
        if not self._safe_publish(self.pub_clock, clock_msg, "/clock"):
            return None
        if not self._safe_publish(
            self.pub_uuv_mujoco_clock, clock_msg, "/uuv_mujoco/clock"
        ):
            return None
        return clock_msg.clock
    except Exception as exc:
        if not self._ros_error_reported:
            self._ros_error_reported = True
            print(f"[ros2_bridge] timestamp acquisition failed: {exc}", flush=True)
        self._ros_ok = False
        return None


__all__ = ["acquire_ros_stamp", "stamp_from_seconds_like"]
