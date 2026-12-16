"""Thruster force update loop for MuJoCo actuators."""

from __future__ import annotations

from typing import Any

import numpy as np
from sim.physics.thruster_voltage import update_supply_voltage

from sim.runtime.thruster_actuator_command import (
    _batch_rotor_forces, _immersed_force, shaped_thruster_command, thruster_force, update_thruster_state,
)
from sim.runtime.thruster_actuator_inflow import force_with_local_inflow
from sim.runtime.thruster_actuator_params import ThrusterUpdateParams, global_thruster_update_params
from sim.runtime.thruster_actuator_wrench import accumulate_thruster_wrench


def update_thruster_forces(runtime: Any, dt: float, *, base_id: int) -> None:
    update_supply_voltage(runtime.perf_cfg, float(runtime.data.time))
    runtime.last_static_force_n = {}
    runtime.last_immersion_scale = {}
    runtime.last_reaction_torque_world = np.zeros(3, dtype=np.float64)
    runtime.last_reaction_torque_body = np.zeros(3, dtype=np.float64)
    runtime.last_force_body = np.zeros(3, dtype=np.float64)
    runtime.last_torque_body = np.zeros(3, dtype=np.float64)
    base_rot = runtime.data.xmat[base_id].reshape(3, 3)
    com_body = runtime.model.body_ipos[base_id].copy()
    params = global_thruster_update_params(runtime)

    forces = None
    if (getattr(runtime, "_batch_rotors", False) and "rpm" in runtime.perf_cfg
            and runtime.perf_cfg.get("active") and runtime.perf_cfg.get("direct")):
        forces = _batch_rotor_forces(runtime, dt, params)
    for name in runtime.all_thruster_names:
        _update_one_thruster(
            runtime=runtime,
            name=name,
            dt=dt,
            base_id=base_id,
            base_rot=base_rot,
            com_body=com_body,
            params=params,
            forces=forces,
        )


def _update_one_thruster(
    *,
    runtime: Any,
    name: str,
    dt: float,
    base_id: int,
    base_rot: np.ndarray,
    com_body: np.ndarray,
    params: ThrusterUpdateParams,
    forces=None,
) -> None:
    aid = runtime.actuator_ids[name]
    lo, hi = runtime.ctrlrange[aid]
    if forces is None:
        state_value = update_thruster_state(runtime, name, dt, params)
        shaped_cmd = shaped_thruster_command(runtime, state_value, params)
        force = thruster_force(runtime, name, shaped_cmd)
    else:
        shaped_cmd = shaped_thruster_command(runtime, runtime.state[name], params)
        force = _immersed_force(runtime, name, forces[name])
    sid = runtime.site_ids.get(name, -1)
    force = force_with_local_inflow(
        runtime,
        name=name,
        aid=aid,
        sid=sid,
        base_id=base_id,
        base_rot=base_rot,
        static_force_n=force,
        command_fraction=shaped_cmd,
        config=params.inflow,
    )
    force = float(min(max(force, lo), hi))
    runtime.data.ctrl[aid] = force
    runtime.force_cmd[name] = force

    accumulate_thruster_wrench(
        runtime,
        name=name,
        aid=aid,
        sid=sid,
        force=force,
        base_id=base_id,
        base_rot=base_rot,
        com_body=com_body,
        reaction_torque_gain=params.reaction_torque_gain,
    )


__all__ = ["update_thruster_forces"]
