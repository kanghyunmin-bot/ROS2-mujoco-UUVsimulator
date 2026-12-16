"""`Ros2Bridge.publish` implementation."""

from __future__ import annotations

import os
import time

from .sensor_snapshot import publish_snapshot
from .ros2_bridge_publish_timing import publish_time_due
from .ros2_bridge_sitl_poll import poll_sitl_servo_if_enabled


def publish(self, data) -> None:
    sim_t = float(data.time)
    controller = getattr(self, "controller", None)
    if getattr(self, "enable_sitl", False):
        native = getattr(self, "native_sensors", None)
        if getattr(native, "_pending_ping", None) is not None:
            native._flush_ping()
        if getattr(native, "_pending_snapshot", None) is not None:
            native._flush_snapshot()
        last = getattr(self, "_fcu_last_pub_t", -1.0)
        schedule = getattr(self, "schedule", None)
        if sim_t < last or (schedule is not None and schedule.last is not None and sim_t < schedule.last):
            self.last_pub_t = -1.0
            last = -1.0
        if schedule is not None:
            epoch = schedule.epoch
            mask = schedule.slot(sim_t)
            phases = getattr(self, "_observation_phases", None)
            if phases is not None:
                if schedule.epoch != epoch:
                    phases.drain()
                phases.run(mask)
        if schedule is None or schedule.shadow:
            period = 1.0 / float(os.environ.get("SITL_SCHED_LOOP_RATE", "400"))
            due = last < 0.0 or sim_t + 1e-9 >= last + period
            if schedule is not None:
                schedule.check(schedule.FCU, mask, due)
            if not due:
                return
        elif not mask & schedule.FCU:
            return
        # Flushing a staged snapshot above can itself enqueue a ping. A sparse
        # caller or reset may already need the private scene on this tick.
        if getattr(native, "_pending_ping", None) is not None:
            native._flush_ping()
        self._fcu_last_pub_t = sim_t
        link = getattr(self, "_plant_link", None)
        if link is not None:
            link.poll(self._sitl_transport)
            link.draw(data)
        poll_sitl_servo_if_enabled(self)
        journal = getattr(self, "job_trace", None)
        if journal is not None:
            journal.mask |= journal.FCU
            started = time.perf_counter()
        snapshot = self._build_and_send_sitl_sensor_snapshot(data)
        if journal is not None:
            journal.snapshot = time.perf_counter() - started
        if snapshot is None:
            return
        if schedule is None or schedule.shadow:
            general_due = publish_time_due(self, sim_t)
            if schedule is not None:
                schedule.check(schedule.GENERAL, mask, general_due)
        else:
            general_due = bool(mask & schedule.GENERAL)
            if general_due:
                self.last_pub_t = sim_t
        if journal is not None and general_due:
            journal.mask |= journal.GENERAL
    else:
        if not publish_time_due(self, sim_t):
            return
        poll_sitl_servo_if_enabled(self)
        snapshot = self._build_and_send_sitl_sensor_snapshot(data)
        if snapshot is None:
            return
        general_due = True
    try:
        publish_snapshot(self, data, sim_t, snapshot, general_due=general_due)
    except Exception as exc:
        # The JSON sensor feed above is part of the flight-control loop.  A
        # stale ROS message overlay or one optional topic must never tear that
        # loop down and leave ArduSub without sensors/heartbeat.  Keep the
        # bridge (and its SITL poll thread) alive while disabling only ROS
        # topic publication for the remainder of this run.
        if getattr(self, "native_sensors", None) is not None:
            raise
        self._ros_ok = False
        print(
            "[ros2] topic publish failed; ROS publishers disabled while "
            f"SITL sensor transport remains active: {exc}",
            flush=True,
        )

    finally:
        # Observations and the controller use the same frozen sample. Finish
        # the send on this tick even if a downstream observation fails.
        if controller is not None:
            if journal is not None:
                started = time.perf_counter()
            controller.finish()
            if journal is not None:
                journal.send += time.perf_counter() - started


def _debug_publish_stage(self, sim_t: float, stage: str) -> None:
    if os.environ.get("ROS2_UUV_PUBLISH_DEBUG", "0") != "1":
        return
    now = time.monotonic()
    next_wall = float(getattr(self, "_publish_debug_next_wall", 0.0))
    if now + 1.0e-9 < next_wall:
        return
    self._publish_debug_next_wall = now + 1.0
    print(
        "[ros2_bridge_debug] "
        f"stage={stage} sim_t={sim_t:.3f} "
        f"last_pub_t={float(getattr(self, 'last_pub_t', -1.0)):.3f} "
        f"sensor_dt={float(getattr(self, 'sensor_dt', 0.0)):.3f} "
        f"enable_ros={int(bool(getattr(self, '_enable_ros', False)))} "
        f"ros_ok={int(bool(getattr(self, '_ros_ok', False)))}",
        flush=True,
    )


__all__ = ["publish"]
