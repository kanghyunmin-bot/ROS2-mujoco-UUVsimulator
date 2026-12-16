"""IMU and DVL vector builders for SITL sensor snapshots."""

from __future__ import annotations

from typing import Any

import numpy as np

from .ros2_sitl_sensor_altitude import dvl_altitude_from_sensor_or_model
from .ros2_sitl_sensor_dvl_state import dvl_velocity_from_snapshot, filtered_site_velocity
from .ros2_sitl_sensor_imu_state import imu_body_vectors_from_snapshot, scaled_accel
from .ros2_state_specific_force import apply_sitl_accel_sign_contract, clipped_specific_force
from .ros2_sitl_sensor_types import BaseKinematicState, ImuDvlState


def _scheduled_accel(owner, force):
    """Keep a single private vector through sign, clipping, cleanup and scaling."""
    a = apply_sitl_accel_sign_contract(owner, force)
    limit = owner._imu_acc_clip_mps2
    np.clip(a, -limit, limit, out=a)
    if not np.isfinite(a).all():
        np.nan_to_num(a, copy=False, nan=0., posinf=0., neginf=0.)
    a[0] *= owner._imu_accel_xy_scale
    a[1] *= owner._imu_accel_xy_scale
    a[2] *= owner._imu_accel_z_scale
    return a


def build_imu_dvl_state(self, data: Any, base: BaseKinematicState, inputs=None) -> ImuDvlState:
    if inputs is not None:
        gyro = inputs.omega_body
        force = inputs.specific_force_body
        if base.zero_vertical_reason:
            if self._sitl_initial_depth_hold_active:
                gyro = np.zeros(3)
            force = -(base.base_rot_enu.T @ inputs.motion.gravity_enu)
        schedule = getattr(self, "schedule", None)
        if schedule is not None and not schedule.shadow:
            acceleration = _scheduled_accel(self, force)
        else:
            signed = apply_sitl_accel_sign_contract(self, force)
            acceleration = scaled_accel(self, clipped_specific_force(self, signed))
        velocity = filtered_site_velocity(self, base, inputs.dvl_velocity_body)
        # Only a measured four-beam solution can yield A50 altitude.
        return ImuDvlState(gyro, acceleration, velocity, None)

    # Legacy direct ROS adapter and its explicit MJCF channel contract.
    gyro = self._sensor_slice(self.model, self.sensor_ids, "imu_gyro", data)
    acc_sensor = self._sensor_slice(self.model, self.sensor_ids, "imu_acc", data)
    dvl_vel_sensor = self._sensor_slice(self.model, self.sensor_ids, "dvl_vel_body", data)
    if getattr(self, "native_sensors", None) is not None:
        depth = self._sensor_slice(self.model, self.sensor_ids, "depth_pos", data)
        if any(v is None or v.shape != (3,) or not np.isfinite(v).all()
               for v in (gyro, acc_sensor, dvl_vel_sensor, depth)):
            raise ValueError("Missing or corrupt native sensor input")
        # A50 altitude comes exclusively from beam geometry. Do not borrow
        # the FCU rangefinder or an ideal altitude when lock is unavailable.
        dvl_altitude_m = None
    else:
        dvl_altitude_m = dvl_altitude_from_sensor_or_model(self, data)
    gyro_bmj, acc_bmj = imu_body_vectors_from_snapshot(self, data, base, gyro, acc_sensor)
    dvl_vel_body_bmj = dvl_velocity_from_snapshot(self, data, base, dvl_vel_sensor, gyro_bmj)

    return ImuDvlState(
        gyro_bmj=gyro_bmj,
        acc_bmj=acc_bmj,
        dvl_vel_body_bmj=dvl_vel_body_bmj,
        dvl_altitude_m=dvl_altitude_m,
    )


__all__ = ["build_imu_dvl_state"]
