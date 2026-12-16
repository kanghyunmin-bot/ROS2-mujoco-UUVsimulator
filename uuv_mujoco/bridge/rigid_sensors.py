"""Rigid-body inputs shared by all modeled sensors, independent of the integrator."""

from dataclasses import dataclass
import math
import numpy as np

from .ros2_math_quat import quat_wxyz_to_rotmat


def _cross(a, b):
    # Scalar arithmetic avoids repeated NumPy indexing for a single 3-vector.
    ax, ay, az = a.tolist()
    bx, by, bz = b.tolist() if isinstance(b, np.ndarray) else b
    return np.array((ay*bz - az*by, az*bx - ax*bz, ax*by - ay*bx))


@dataclass(frozen=True, slots=True)
class BodyMotion:
    """One private physics sample at the body origin, with SI units and ENU world axes."""

    time_s: float
    position_enu: np.ndarray
    quaternion_wxyz: np.ndarray
    velocity_enu: np.ndarray
    omega_body: np.ndarray
    acceleration_enu: np.ndarray
    alpha_body: np.ndarray
    gravity_enu: np.ndarray

    def __post_init__(self):
        if not math.isfinite(self.time_s) or self.time_s < 0:
            raise ValueError("Invalid kinematics time")
        for key in ("position_enu", "quaternion_wxyz", "velocity_enu", "omega_body",
                    "acceleration_enu", "alpha_body", "gravity_enu"):
            v = np.array(getattr(self, key), dtype=float, copy=True)
            shape = (4,) if key == "quaternion_wxyz" else (3,)
            # For three or four elements a NumPy reduction costs more than
            # checking the scalars. Keep the private, read-only copies.
            if v.shape != shape or not all(map(math.isfinite, v.tolist())):
                raise ValueError(f"Invalid kinematics vector {key}")
            v.flags.writeable = False
            object.__setattr__(self, key, v)
        q = self.quaternion_wxyz
        if abs(q @ q - 1.) > 1e-5:
            raise ValueError("Invalid kinematics orientation")


@dataclass(frozen=True, slots=True)
class MountInputs:
    """Physical stimuli before sensor errors, capture clocks, loss and latency."""

    motion: BodyMotion
    rotation: np.ndarray
    omega_body: np.ndarray
    specific_force_body: np.ndarray
    dvl_velocity_body: np.ndarray
    bar_position_enu: np.ndarray
    bar_velocity_enu: np.ndarray


@dataclass(frozen=True, slots=True)
class SensorMounts:
    """Offsets from the hull origin. IMU and DVL vectors are resolved in body axes."""

    imu: np.ndarray
    dvl: np.ndarray
    bar: np.ndarray

    def observe(self, motion: BodyMotion) -> MountInputs:
        """Resolve tangential and centripetal acceleration and off-center velocities."""
        rot = quat_wxyz_to_rotmat(motion.quaternion_wxyz)
        w = motion.omega_body
        specific = rot.T @ (motion.acceleration_enu - motion.gravity_enu)
        specific += _cross(motion.alpha_body, self.imu) + _cross(w, _cross(w, self.imu))
        return MountInputs(
            motion, rot, w, specific,
            rot.T @ motion.velocity_enu + _cross(w, self.dvl),
            motion.position_enu + rot @ self.bar,
            motion.velocity_enu + rot @ _cross(w, self.bar),
        )
