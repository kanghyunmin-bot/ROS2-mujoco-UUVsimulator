"""Custom diagonal hydrodynamic damping and added-mass application."""

from __future__ import annotations

from typing import Any

import numpy as np

from physics.hull import diagonal_wrench


def apply_custom_hydrodynamics(
    runtime: Any,
    *,
    base_rot: np.ndarray,
    lin_vel_body: np.ndarray,
    rel_lin_vel_world: np.ndarray,
    nu_rel_body: np.ndarray,
    rel_acc_body: np.ndarray,
    coefficient_scales,
    submerged: float,
    dt: float | None = None,
) -> None:
    hyd = runtime.hydrodynamics
    data = runtime.data
    base_id = int(runtime.base_id)
    surface_weight = max(0.0, 4.0 * submerged * (1.0 - submerged))
    if hyd.surface_heave_damping > 1e-9 and surface_weight > 1e-9:
        surface_force_world = np.array(
            [0.0, 0.0, -hyd.surface_heave_damping * surface_weight * float(rel_lin_vel_world[2])],
            dtype=np.float64,
        )
        data.xfrc_applied[base_id, 0:3] += surface_force_world

    rel_flow_world = hyd.water_current_world - (base_rot @ lin_vel_body)
    immersed_added_mass = hyd.added_mass_diag * coefficient_scales.added_mass_diag * submerged
    immersed_linear_damping = (
        hyd.linear_damping_diag * coefficient_scales.linear_damping_diag * submerged
    )
    immersed_quadratic_damping = (
        hyd.quadratic_damping_diag * coefficient_scales.quadratic_damping_diag * submerged
    )
    reverse = getattr(hyd, "negative_velocity_damping", None)
    if reverse is not None:
        # Choose by vehicle velocity relative to water before applying heave scaling.
        negative = nu_rel_body[:3] < 0.
        for target, scale, coeff in (
            (immersed_linear_damping, coefficient_scales.linear_damping_diag, reverse[0]),
            (immersed_quadratic_damping, coefficient_scales.quadratic_damping_diag, reverse[1]),
        ):
            np.copyto(target[:3], coeff * scale[:3] * submerged, where=negative)
    immersed_linear_damping[2] *= hyd.heave_damping_scale
    immersed_quadratic_damping[2] *= hyd.heave_damping_scale
    # Positive profile asymmetry increases drag during right turns (negative FLU yaw rate).
    asymmetry = getattr(hyd, "yaw_damping_asymmetry", 0.0)
    if asymmetry:
        immersed_linear_damping[5] *= 1.0 - np.sign(nu_rel_body[5]) * asymmetry

    hydro_wrench_body = diagonal_wrench(
        nu_rel_body, rel_acc_body, immersed_linear_damping,
        immersed_quadratic_damping, immersed_added_mass,
    )

    memory = getattr(runtime, "planar_fluid_memory", None)
    # A paused frame evaluates loads at the next step's timestamp. It must
    # leave both the parcel velocity and its integration clock untouched.
    if memory is not None and dt != 0.:
        if np.any(hyd.added_mass_diag[:2]):
            raise ValueError("Planar fluid memory requires zero diagonal XY added mass")
        matrix = getattr(hyd, "full_matrix_hydrodynamics", None)
        if matrix is not None and matrix.active and np.any(matrix.config.added_mass_6x6[:2]):
            raise ValueError("Planar fluid memory conflicts with full-matrix XY added mass")
        if runtime.initial_depth_hold.get("active", False):
            memory.reset()
        else:
            velocity = nu_rel_body[:2]
            damping = immersed_linear_damping[:2]
            # Preserve the existing quadratic drag and all other axes.
            hydro_wrench_body[:2] += damping * velocity + memory.force(
                data.time, runtime.model.opt.timestep if dt is None else dt, base_rot[:, :2],
                velocity, damping, submerged,
            )

    disk = getattr(runtime, "transverse_disk", None)
    if disk is not None and submerged > 0.:
        # Standard site motors hold signed newtons between command updates.
        hydro_wrench_body += submerged * disk.wrench(nu_rel_body, data.ctrl)

    data.xfrc_applied[base_id, 0:3] += base_rot @ hydro_wrench_body[:3]
    data.xfrc_applied[base_id, 3:6] += base_rot @ hydro_wrench_body[3:]
    runtime.last_flow_world = rel_flow_world


__all__ = ["apply_custom_hydrodynamics"]
