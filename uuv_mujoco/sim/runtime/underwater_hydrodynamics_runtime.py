"""Hydrodynamic underwater wrench runtime helpers."""

from __future__ import annotations

from typing import Any

import numpy as np

from sim.physics.experimental_loads import transfer_wrench
from sim.runtime.underwater_custom_dispatch import apply_or_clear_custom_hydrodynamics
from sim.runtime.underwater_full_matrix_hydrodynamics import (
    apply_full_matrix_hydrodynamics,
)
from sim.runtime.underwater_hydrodynamics_extra import apply_empirical_pitch_lift_heave
from sim.runtime.underwater_relative_acceleration import update_relative_acceleration
from sim.runtime.underwater_residual_dispatch import apply_enabled_residual_wrenches


def apply_hydrodynamic_wrenches(
    runtime: Any,
    *,
    dt: float,
    base_rot: np.ndarray,
    lin_vel_body: np.ndarray,
    rel_lin_vel_body: np.ndarray,
    rel_lin_vel_world: np.ndarray,
    ang_vel_body: np.ndarray,
    nu_rel_body: np.ndarray,
    rel_acc_body: np.ndarray,
    coefficient_scales,
    submerged: float,
    buoyancy_submerged: float,
) -> None:
    apply_or_clear_custom_hydrodynamics(
        runtime,
        dt=dt,
        base_rot=base_rot,
        lin_vel_body=lin_vel_body,
        rel_lin_vel_world=rel_lin_vel_world,
        nu_rel_body=nu_rel_body,
        rel_acc_body=rel_acc_body,
        coefficient_scales=coefficient_scales,
        submerged=submerged,
    )
    transfer = getattr(runtime, "body_transfer", None)
    line = getattr(runtime, "tension_line", None)
    if transfer is not None or line is not None:
        target = runtime.data.xfrc_applied[runtime.base_id]
        if transfer is not None:
            load = submerged * transfer_wrench(nu_rel_body, transfer)
            target[:3] += base_rot @ load[:3]
            target[3:] += base_rot @ load[3:]
        if line is not None:
            force, moment = line.wrench(
                runtime.data.xipos[runtime.base_id], base_rot,
                base_rot @ lin_vel_body, ang_vel_body,
            )
            target[:3] += force
            target[3:] += moment

    apply_full_matrix_hydrodynamics(
        runtime,
        base_rot=base_rot,
        nu_rel_body=nu_rel_body,
        rel_acc_body=rel_acc_body,
        submerged=submerged,
    )
    apply_enabled_residual_wrenches(
        runtime,
        base_rot=base_rot,
        rel_lin_vel_body=rel_lin_vel_body,
        ang_vel_body=ang_vel_body,
        nu_rel_body=nu_rel_body,
        rel_acc_body=rel_acc_body,
        submerged=submerged,
    )
    apply_empirical_pitch_lift_heave(
        runtime,
        base_rot=base_rot,
        rel_lin_vel_body=rel_lin_vel_body,
        ang_vel_body=ang_vel_body,
        buoyancy_submerged=buoyancy_submerged,
    )


__all__ = ["update_relative_acceleration", "apply_hydrodynamic_wrenches"]
