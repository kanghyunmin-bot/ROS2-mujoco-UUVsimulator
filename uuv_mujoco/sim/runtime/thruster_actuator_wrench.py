"""Wrench accumulation helpers for MuJoCo thruster force updates."""

from __future__ import annotations

import numpy as np

from physics.t200 import _reaction_torque


def accumulate_thruster_wrench(
    runtime,
    *,
    name: str,
    aid: int,
    sid: int,
    force: float,
    base_id: int,
    base_rot: np.ndarray,
    com_body: np.ndarray,
    reaction_torque_gain: float,
) -> None:
    # Rigid base mounts are already expressed in the required frame. Keep
    # the world-space path for moving or otherwise non-base-mounted sites.
    fixed = getattr(runtime, "_fixed_mounts", {}).get(name)
    if fixed is not None and fixed[0] == base_id:
        _, fdir, arm_moment = fixed
        runtime.last_force_body += fdir * force
        torque_body = arm_moment * force
    else:
        fdir, torque_body = _moving_mount(runtime, aid, sid, force, base_id, base_rot)
    runtime.last_torque_body += torque_body
    if reaction_torque_gain:
        shaft = fdir * _reaction_torque(force, runtime.prop_spin_sign.get(name, 1.0), reaction_torque_gain)
        if not hasattr(runtime, "last_reaction_torque_body"):
            runtime.last_reaction_torque_body = np.zeros(3)
        runtime.last_reaction_torque_body += shaft
        runtime.last_reaction_torque_world += base_rot @ shaft
    yaw_scale = float(runtime.yaw_torque_thruster_scales.get(name, runtime.yaw_torque_scale))
    if abs(yaw_scale - 1.0) > 1.0e-9 and name in runtime.yaw_thrusters and sid >= 0:
        extra = torque_body[2] * (yaw_scale - 1.0)
        if not hasattr(runtime, "last_reaction_torque_body"):
            runtime.last_reaction_torque_body = np.zeros(3)
        runtime.last_reaction_torque_body[2] += extra
        runtime.last_reaction_torque_world += base_rot[:, 2] * extra


def _moving_mount(runtime, aid, sid, force, base_id, base_rot):
    gear_direction = runtime.model.actuator_gear[aid, :3]
    gear_direction = gear_direction / (np.linalg.norm(gear_direction) + 1e-9)
    if sid >= 0:
        site_rotation_world = np.asarray(
            runtime.data.site_xmat[sid],
            dtype=np.float64,
        ).reshape(3, 3)
        world_dir = site_rotation_world @ gear_direction
        r_world = (
            np.asarray(runtime.data.site_xpos[sid], dtype=np.float64)
            - np.asarray(runtime.data.xipos[base_id], dtype=np.float64)
        )
        r_body = base_rot.T @ r_world
        fdir = base_rot.T @ world_dir
    else:
        fdir = gear_direction
        world_dir = base_rot @ fdir
        r_body = np.zeros(3, dtype=np.float64)
    force_body = fdir * force
    runtime.last_force_body += force_body
    # Both vectors are body-frame 3-vectors. Reuse their moment for yaw scaling.
    rx, ry, rz = r_body
    fx, fy, fz = force_body
    torque_body = np.array((ry * fz - rz * fy, rz * fx - rx * fz, rx * fy - ry * fx))
    return fdir, torque_body


def reaction_torque_world_for_rotation(runtime, base_rot: np.ndarray) -> np.ndarray:
    """Rotate the cached body-fixed reaction torque at the physics cadence."""

    torque_body = getattr(runtime, "last_reaction_torque_body", None)
    if torque_body is None:
        return np.asarray(runtime.last_reaction_torque_world, dtype=np.float64)
    return np.asarray(base_rot, dtype=np.float64) @ np.asarray(
        torque_body,
        dtype=np.float64,
    )


__all__ = ["accumulate_thruster_wrench", "reaction_torque_world_for_rotation"]
