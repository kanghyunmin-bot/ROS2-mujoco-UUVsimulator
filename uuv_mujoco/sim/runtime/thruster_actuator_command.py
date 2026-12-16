"""Command-to-force conversion helpers for MuJoCo thruster updates."""

from __future__ import annotations

import numpy as np

from physics.hydrodynamics_helpers import shape_thruster_command
from sim.physics.thruster_dynamics import thruster_response
from sim.physics.thruster_force_model import force_from_shaped_command
from sim.physics.thruster_force_performance import ESC_DEADBAND_US, native_pwm_direction
from physics.t200 import _advance_rotor, _static_thrust
from sim.runtime.thruster_actuator_immersion import force_immersion_scale
from sim.runtime.thruster_actuator_params import ThrusterUpdateParams, thruster_tau


def update_thruster_state(runtime, name: str, dt: float, params: ThrusterUpdateParams) -> float:
    target_norm = min(max(float(runtime.target[name]), -params.command_limit), params.command_limit)
    tau_up, tau_down = thruster_tau(runtime, name, params)
    perf = runtime.perf_cfg
    if "rpm" in perf:
        runtime.rotor_rpm[name], runtime.state[name] = _advance_rotor(
            perf, name, target_norm, runtime.rotor_rpm.get(name, 0.0), dt, tau_up, tau_down
        )
    else:
        if perf.get("active") and perf.get("direct") and abs(target_norm) <= ESC_DEADBAND_US / 400.0:
            target_norm = 0.0
        runtime.state[name] = thruster_response(runtime.state[name], target_norm, dt, tau_up, tau_down)
    return float(runtime.state[name])


def shaped_thruster_command(runtime, state_value: float, params: ThrusterUpdateParams) -> float:
    if runtime.perf_cfg.get("active") and runtime.perf_cfg.get("direct"):
        return min(max(state_value, -1.0), 1.0)
    return shape_thruster_command(state_value, params.deadzone, params.command_limit)


def thruster_force(runtime, name: str, shaped_cmd: float) -> float:
    perf = runtime.perf_cfg
    if "rpm" in perf:
        force = _static_thrust(perf, name, runtime.rotor_rpm[name]) * float(
            runtime.thruster_direct_scale.get(name, 1.0)
        )
    else:
        force = force_from_shaped_command(
            name=name,
            command_shaped=shaped_cmd,
            gain=float(runtime.thruster_scale.get(name, 1.0)),
            perf_cfg=perf,
            thruster_direct_scale=runtime.thruster_direct_scale,
            thruster_global=runtime.thruster_global,
            thruster_force_max=runtime.thruster_force_max,
            thruster_reverse_asymmetry=runtime.thruster_reverse_asymmetry,
        )
    return _immersed_force(runtime, name, force)


def _immersed_force(runtime, name, force):
    immersion = force_immersion_scale(runtime, name)
    if hasattr(runtime, "last_static_force_n"):
        runtime.last_static_force_n[name] = float(force)
        runtime.last_immersion_scale[name] = float(immersion)
    return float(force * immersion)


def _batch_rotor_forces(runtime, dt, params):
    """Batch the three measured curve lookups, preserving scalar reversal dynamics."""
    c = runtime.perf_cfg
    names = runtime.all_thruster_names
    directions = [native_pwm_direction(name, c) for name in names]
    limit = params.command_limit
    pulses = []
    for name, sign in zip(names, directions, strict=True):
        cmd = min(max(float(runtime.target[name]), -limit), limit)
        pwm = 1500.0 + 400.0 * sign * cmd
        pulses.append(pwm)
    targets = np.interp(pulses, c["pwm"], c["rpm"])
    speeds = []
    for name, sign, pulse, target in zip(names, directions, pulses, targets, strict=True):
        goal = 0.0 if abs(pulse - 1500.) <= ESC_DEADBAND_US else sign * float(target)
        up, down = thruster_tau(runtime, name, params)
        rpm = thruster_response(runtime.rotor_rpm.get(name, 0.), goal, dt, up, down)
        runtime.rotor_rpm[name] = rpm
        speeds.append(sign * rpm)
    drives = np.interp(speeds, c["rotor_rpm_knots"], c["rotor_pwm_knots"])
    thrusts = np.interp(speeds, c["rotor_rpm_knots"], c["rotor_force_knots"])
    result = {}
    for name, sign, drive, force in zip(names, directions, drives, thrusts, strict=True):
        runtime.state[name] = sign * float(drive - 1500.) / 400.
        result[name] = sign * float(force) * float(runtime.thruster_direct_scale.get(name, 1.))
    return result


__all__ = ["shaped_thruster_command", "thruster_force", "update_thruster_state"]
