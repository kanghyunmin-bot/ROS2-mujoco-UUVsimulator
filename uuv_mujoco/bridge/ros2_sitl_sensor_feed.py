"""SITL sensor-feed snapshot builder for Ros2Bridge.publish."""

from __future__ import annotations

import time

import mujoco

from .ros2_sitl_sensor_kinematics import build_base_kinematic_state
from .ros2_sitl_sensor_transport import send_sitl_sensor_state
from .ros2_sitl_sensor_types import Ros2SensorSnapshot
from .ros2_sitl_sensor_vectors import build_imu_dvl_state
from .ros2_sitl_sensor_vertical import build_bar30_vertical_state
from .ros2_imu_bar30_sensor_runtime import advance_imu_bar30_sensor_runtime


def build_and_send_sitl_sensor_snapshot(self, data: mujoco.MjData) -> Ros2SensorSnapshot | None:
    """Build one MuJoCo sensor snapshot and feed SITL JSON sensors when enabled."""

    source = getattr(self, "sensor_input", None)
    inputs = None if source is None else source.capture(data)
    base = build_base_kinematic_state(self, data, inputs)
    if base is None:
        return None

    imu_dvl = build_imu_dvl_state(self, data, base, inputs)
    worker = getattr(getattr(self, "native_sensors", None), "_dvl_worker", None)
    if worker is not None:
        worker.begin_tick(self, data, imu_dvl.dvl_vel_body_bmj)
    vertical = build_bar30_vertical_state(self, data, base, inputs)
    if getattr(self, "_imu_bar30_sensor_runtime_configured", False):
        imu_dvl, vertical, imu_deliveries, bar30_deliveries = (
            advance_imu_bar30_sensor_runtime(self, base, imu_dvl, vertical)
        )
    else:
        # Preserve the small fake-bridge/testing surface used by standalone
        # kinematics checks; constructed Ros2Bridge instances always configure
        # the models before this path is reached.
        imu_deliveries = ()
        bar30_deliveries = ()
    # Wait for the first modeled samples before feeding the local FCU.
    if source is None or (
        self._imu_sensor_latest_capture is not None
        and self._bar30_sensor_latest_capture is not None
    ):
        journal = getattr(self, "job_trace", None)
        if journal is not None:
            started = time.perf_counter()
        send_sitl_sensor_state(self, base, imu_dvl, vertical)
        if journal is not None:
            journal.send = time.perf_counter() - started

    return Ros2SensorSnapshot(
        base_pos_enu=base.base_pos_enu,
        base_rot_enu=base.base_rot_enu,
        quat_base=base.quat_base,
        base_vel_enu=base.base_vel_enu,
        gyro_bmj=imu_dvl.gyro_bmj,
        acc_bmj=imu_dvl.acc_bmj,
        dvl_vel_body_bmj=imu_dvl.dvl_vel_body_bmj,
        dvl_altitude_m=imu_dvl.dvl_altitude_m,
        bar30_pressure_pa=vertical.bar30_pressure_pa,
        ros_depth_m=vertical.ros_depth_m,
        imu_sensor_deliveries=imu_deliveries,
        bar30_sensor_deliveries=bar30_deliveries,
    )


__all__ = ["Ros2SensorSnapshot", "build_and_send_sitl_sensor_snapshot"]
