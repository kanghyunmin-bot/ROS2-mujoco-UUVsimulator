"""Causal release of a free body from asynchronous tracking and IMU records.

World vectors use the simulation world axes. Attitude and angular velocity refer
to the body axes. Depth remains anchored by the independent pressure site.
"""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation


def _sample(series, when, width, max_age):
    a = np.asarray(series, dtype=float)
    if a.ndim != 2 or a.shape[1] != width or not np.isfinite(when):
        raise ValueError("Invalid timed state")
    times = a[:, 0]
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError("Invalid state clock")
    i = np.searchsorted(times, when, side="right") - 1
    if i < 0 or when - times[i] > max_age or not np.isfinite(a[i]).all():
        raise ValueError("Missing or stale release state")
    return a[i, 1:], float(when - times[i])


@dataclass(frozen=True)
class MeasuredRelease:
    xy: tuple
    rpy: tuple
    velocity_body: tuple
    omega_body: tuple
    ages: tuple

    def configure(self, args):
        """Supply pose and twist before constructing the depth hold."""
        args.initial_position_xy = list(self.xy)
        args.initial_rpy_rad = list(self.rpy)
        args.release_linear_velocity_body = list(self.velocity_body)
        args.release_angular_velocity_body = list(self.omega_body)

    def check_free_joint(self, qpos, qvel, sensor_depth, target_depth):
        """Fail if a reset, frame mix-up or stale hold discarded the seed."""
        r = Rotation.from_euler("xyz", self.rpy)
        q = np.asarray(qpos, dtype=float)
        u = np.asarray(qvel, dtype=float)
        if q.shape != (7,) or u.shape != (6,) or not np.isfinite(np.r_[q,u,sensor_depth,target_depth]).all():
            raise ValueError("Invalid free joint")
        measured = Rotation.from_quat(q[[4,5,6,3]])
        errors = [np.linalg.norm(q[:2]-self.xy), (r.inv()*measured).magnitude(),
                  np.linalg.norm(u[:3]-r.apply(self.velocity_body)),
                  np.linalg.norm(u[3:]-self.omega_body), abs(sensor_depth-target_depth)]
        if max(errors) > 1e-6 or abs(np.linalg.norm(q[3:])-1) > 1e-6:
            raise ValueError(f"Release mismatch (xy, rotation, v, omega, depth): {errors}")
        return [float(e) for e in errors]


def measured_release(when, position, velocity, attitude, *, marker_body=(0.,0.,0.)):
    """Propagate the last marker sample, then transport its twist to base_link.

    Input rows are time followed by world XYZ, world velocity XYZ, and body
    roll/pitch/yaw + body angular velocity XYZ, respectively. Angles in radians.
    The marker offset is from base_link to the tracked point, in body metres.
    """
    p, dp = _sample(position, when, 4, .04)
    v, dv = _sample(velocity, when, 4, .04)
    a, da = _sample(attitude, when, 7, .16)
    lever = np.asarray(marker_body, dtype=float)
    if lever.shape != (3,) or not np.isfinite(lever).all():
        raise ValueError("Invalid tracking marker")
    w = a[3:]
    rot = Rotation.from_euler("xyz", a[:3]) * Rotation.from_rotvec(w*da)
    xyz = p + v*dp - rot.apply(lever)
    vb = rot.inv().apply(v) - np.cross(w, lever)
    return MeasuredRelease(tuple(xyz[:2]), tuple(rot.as_euler("xyz")),
                           tuple(vb), tuple(w), (dp, dv, da))
