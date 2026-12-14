"""Device-resident T200 RPM, thrust and electrical response for fixed mounts.

This path accepts flat water and one world-frame current per world. Variable
surface or spatial current sampling needs an explicit device-side adapter.
"""
from __future__ import annotations

import numpy as np
import warp as wp

from sim.runtime.thruster_actuator_params import global_thruster_update_params, thruster_tau


@wp.func
def _voltage_value(table: wp.array2d(dtype=wp.float64), grid: wp.array(dtype=wp.float64),
                   voltage: wp.float64, col: int):
    hi = int(0)
    for j in range(grid.shape[0]):
        if grid[j] < voltage:
            hi = j + 1
    hi = wp.min(hi, grid.shape[0] - 1)
    lo = wp.max(hi - 1, 0)
    t = wp.float64(0.0)
    if hi != lo:
        t = (voltage - grid[lo]) / (grid[hi] - grid[lo])
    return table[lo, col] + t * (table[hi, col] - table[lo, col])


@wp.func
def _sample_pwm(table: wp.array2d(dtype=wp.float64), grid: wp.array(dtype=wp.float64),
                pwm_grid: wp.array(dtype=wp.float64), voltage: wp.float64, pwm: wp.float64):
    left = int(0)
    hi = int(pwm_grid.shape[0] - 1)
    while left < hi:
        mid = (left + hi) // 2
        if pwm_grid[mid] < pwm:
            left = mid + 1
        else:
            hi = mid
    lo = wp.max(hi - 1, 0)
    a = _voltage_value(table, grid, voltage, lo)
    if lo == hi:
        return a
    b = _voltage_value(table, grid, voltage, hi)
    t = wp.clamp((pwm - pwm_grid[lo]) / (pwm_grid[hi] - pwm_grid[lo]), wp.float64(0.0), wp.float64(1.0))
    return a + t * (b - a)


@wp.func
def _rpm_knot(rpms: wp.array2d(dtype=wp.float64), forces: wp.array2d(dtype=wp.float64),
              grid: wp.array(dtype=wp.float64), pwm: wp.array(dtype=wp.float64),
              voltage: wp.float64, index: int):
    x = _voltage_value(rpms, grid, voltage, index)
    if x == wp.float64(0.0):
        return wp.vec3d(x, wp.float64(1500.0), wp.float64(0.0))
    # Retain the outermost command on a saturated RPM plateau.
    i = int(index)
    if x < wp.float64(0.0):
        while i > 0:
            if _voltage_value(rpms, grid, voltage, i-1) != x:
                break
            i -= 1
    else:
        while i+1 < pwm.shape[0]:
            if _voltage_value(rpms, grid, voltage, i+1) != x:
                break
            i += 1
    return wp.vec3d(x, pwm[i], _voltage_value(forces, grid, voltage, i))


@wp.func
def _inverse_rpm(rpms: wp.array2d(dtype=wp.float64), forces: wp.array2d(dtype=wp.float64),
                 grid: wp.array(dtype=wp.float64), pwm: wp.array(dtype=wp.float64),
                 voltage: wp.float64, rpm: wp.float64):
    # Each measured slice is monotone by construction. A convex voltage
    # interpolation keeps that order, so both outputs share one binary search.
    lo = int(0)
    hi = int(pwm.shape[0] - 1)
    while lo < hi:
        mid = (lo + hi) // 2
        if _voltage_value(rpms, grid, voltage, mid) < rpm:
            lo = mid + 1
        else:
            hi = mid
    b = _rpm_knot(rpms, forces, grid, pwm, voltage, hi)
    if hi == 0 or rpm >= b[0]:
        return b
    a = _rpm_knot(rpms, forces, grid, pwm, voltage, hi-1)
    t = (rpm - a[0]) / (b[0] - a[0])
    return a + (b-a)*t


@wp.kernel
def _update(ids: wp.array(dtype=int), pose: wp.array(dtype=wp.transform), twist: wp.array(dtype=wp.spatial_vector),
            targets: wp.array2d(dtype=wp.float32), dt: wp.array(dtype=wp.float32), currents: wp.array(dtype=wp.vec3),
            voltage: wp.array(dtype=wp.float32), grid: wp.array(dtype=wp.float64), pwm_grid: wp.array(dtype=wp.float64),
            rpm_surface: wp.array2d(dtype=wp.float64), force_surface: wp.array2d(dtype=wp.float64),
            current_surface: wp.array2d(dtype=wp.float64),
            positions: wp.array(dtype=wp.vec3), axes: wp.array(dtype=wp.vec3), com: wp.vec3,
            direction: wp.array(dtype=wp.float64), up: wp.array(dtype=wp.float64), down: wp.array(dtype=wp.float64),
            scale: wp.array(dtype=wp.float64), low: wp.array(dtype=wp.float64), high: wp.array(dtype=wp.float64),
            air: float, half: float, water_z: float, linear_immersion: int, limit: float,
            inflow_enabled: int, inflow_ref: float, inflow_min_ref: float, inflow_exp: float,
            inflow_gain: float, inflow_min: float, inflow_max: float,
            rpm: wp.array2d(dtype=wp.float32), drive: wp.array2d(dtype=wp.float32),
            amps: wp.array2d(dtype=wp.float32), power: wp.array2d(dtype=wp.float32),
            force: wp.array2d(dtype=wp.float32), ctrl: wp.array(dtype=wp.float32),
            invalid: wp.array2d(dtype=int)):
    world, motor = wp.tid()
    index = world * targets.shape[1] + motor
    step = dt[world]
    if step < 0.0:
        ctrl[index] = force[world, motor]
        return
    v = wp.float64(voltage[world])
    if not wp.isfinite(v) or v < grid[0] or v > grid[grid.shape[0] - 1]:
        invalid[world, motor] = 1
        ctrl[index] = wp.float32(wp.nan)
        return
    invalid[world, motor] = 0
    sign = direction[motor]
    command = wp.clamp(wp.float64(targets[world, motor]), -wp.float64(limit), wp.float64(limit))
    pwm = wp.float64(1500.0) + wp.float64(400.0) * sign * command
    target = wp.float64(0.0)
    if wp.abs(pwm - wp.float64(1500.0)) > wp.float64(25.0):
        target = sign * _sample_pwm(rpm_surface, grid, pwm_grid, v, pwm)
    old = wp.float64(rpm[world, motor])
    current = old
    delta = wp.float64(step)
    if delta > wp.float64(0.0):
        if old * target >= wp.float64(0.0):
            tau = down[motor]
            if wp.abs(target) >= wp.abs(old):
                tau = up[motor]
            current = old + (wp.float64(1.0) - wp.exp(-delta / tau)) * (target - old)
        else:
            cross_t = down[motor] * wp.log(wp.float64(1.0) + wp.abs(old / target))
            if delta <= cross_t:
                current = target + (old - target) * wp.exp(-delta / down[motor])
            else:
                current = (wp.float64(1.0) - wp.exp(-(delta - cross_t) / up[motor])) * target
    knot = _inverse_rpm(rpm_surface, force_surface, grid, pwm_grid, v, sign * current)
    pulse = knot[1]
    equivalent = sign * (pulse - wp.float64(1500.0)) / wp.float64(400.0)
    thrust = sign * knot[2] * scale[motor]
    q = wp.transform_get_rotation(pose[ids[world]])
    origin = wp.transform_get_translation(pose[ids[world]])
    site = origin + wp.quat_rotate(q, positions[motor])
    depth = (water_z - site[2]) / wp.max(half, 1.0e-6)
    fraction = wp.clamp((depth + 1.0) * 0.5, 0.0, 1.0)
    if linear_immersion == 0:
        d = wp.clamp(depth, -1.0, 1.0)
        fraction = 0.5 + 0.75 * d - 0.25 * d * d * d
    thrust = thrust * wp.float64(air + (1.0 - air) * fraction)
    if inflow_enabled == 1 and wp.abs(thrust) > wp.float64(1.0e-12):
        vel = wp.spatial_top(twist[ids[world]])
        angular = wp.spatial_bottom(twist[ids[world]])
        arm = wp.quat_rotate(q, positions[motor] - com)
        axis = wp.quat_rotate(q, axes[motor])
        normal = wp.normalize(axis)
        signed = wp.float32(1.0)
        if thrust < wp.float64(0.0):
            signed = wp.float32(-1.0)
        advance = wp.dot(vel + wp.cross(angular, arm) - currents[world], normal) * signed
        reference = wp.max(inflow_min_ref, inflow_ref * wp.pow(wp.clamp(wp.abs(wp.float32(equivalent)), 0.0, 1.0), inflow_exp))
        multiplier = wp.clamp(1.0 - inflow_gain * advance / reference, inflow_min, inflow_max)
        thrust *= wp.float64(multiplier)
    thrust = wp.clamp(thrust, low[motor], high[motor])
    native_drive = sign * equivalent
    current_pwm = wp.float64(1500.0)
    if wp.abs(native_drive * wp.float64(400.0)) > wp.float64(25.0):
        current_pwm += native_drive * wp.float64(400.0)
    current_a = _sample_pwm(current_surface, grid, pwm_grid, v, current_pwm)
    rpm[world, motor] = wp.float32(current)
    drive[world, motor] = wp.float32(equivalent)
    amps[world, motor] = wp.float32(current_a)
    power[world, motor] = wp.float32(current_a * v)
    force[world, motor] = wp.float32(thrust)
    ctrl[index] = wp.float32(thrust)


@wp.kernel
def _reaction(ids: wp.array(dtype=int), pose: wp.array(dtype=wp.transform), force: wp.array2d(dtype=wp.float32),
              axes: wp.array(dtype=wp.vec3), arm_moment: wp.array(dtype=wp.vec3), spin: wp.array(dtype=wp.float32),
              yaw_factor: wp.array(dtype=wp.float32), gain: float, output: wp.array(dtype=wp.vec3)):
    world = wp.tid()
    result = wp.vec3()
    for motor in range(force.shape[1]):
        f = force[world, motor]
        result += axes[motor] * (-spin[motor] * gain * f)
        result += wp.vec3(0.0, 0.0, arm_moment[motor][2] * yaw_factor[motor] * f)
    output[world] = wp.quat_rotate(wp.transform_get_rotation(pose[ids[world]]), result)


class WarpT200:
    """T200 array in actuator-index order, retaining device state across calls.

    `currents` is one uniform world-frame velocity per world. Water surface is
    flat. Invalid device voltage sets `invalid` and the corresponding ctrl to
    NaN, allowing the caller to stop rather than silently clamp or fall back.
    """
    def __init__(self, actuator, hull_ids, device):
        ids = np.asarray(hull_ids)
        if ids.ndim != 1 or ids.dtype != np.int32 or not len(ids) or len(np.unique(ids)) != len(ids) or np.any(ids < 0):
            raise ValueError("expected unique nonnegative int32 hull IDs")
        if actuator.surface_height_sampler is not None:
            raise ValueError("dynamic surface sampler is not supported by WarpT200")
        perf = actuator.perf_cfg
        if not perf.get("active") or not perf.get("direct") or any(k not in perf for k in
                ("rpm_surface", "force_surface", "current_surface", "voltage_grid", "pwm")):
            raise ValueError("WarpT200 requires measured direct RPM, force and current surfaces")
        count = actuator.model.nu
        names = [None] * count
        for name, aid in actuator.actuator_ids.items():
            if aid < 0 or aid >= count or names[aid] is not None:
                raise ValueError("invalid actuator index mapping")
            names[aid] = name
        if any(name is None or name not in actuator.all_thruster_names for name in names):
            raise ValueError("all actuators must map to fixed T200 mounts")
        bodies = [actuator._fixed_mounts[name][0] for name in names]
        if len(set(bodies)) != 1:
            raise ValueError("thrusters must share one fixed hull body")
        params = global_thruster_update_params(actuator)
        self.device, self.worlds, self.nu = device, len(ids), count
        self.ids = wp.array(ids, dtype=int, device=device)
        self.grid = wp.array(perf["voltage_grid"], dtype=wp.float64, device=device)
        self.pwm_grid = wp.array(perf["pwm"], dtype=wp.float64, device=device)
        self.rpm_surface = wp.array(perf["rpm_surface"], dtype=wp.float64, device=device)
        self.force_surface = wp.array(perf["force_surface"], dtype=wp.float64, device=device)
        self.current_surface = wp.array(perf["current_surface"], dtype=wp.float64, device=device)
        self.voltage = wp.array(np.full(len(ids), perf["selected_voltage"], np.float32), dtype=wp.float32, device=device)
        positions = np.array([actuator.model.site_pos[actuator.site_ids[n]] for n in names], dtype=np.float32)
        axes = np.array([actuator._fixed_mounts[n][1] for n in names], dtype=np.float32)
        moments = np.array([actuator._fixed_mounts[n][2] for n in names], dtype=np.float32)
        self.positions = wp.array(positions, dtype=wp.vec3, device=device)
        self.axes = wp.array(axes, dtype=wp.vec3, device=device)
        self.moments = wp.array(moments, dtype=wp.vec3, device=device)
        self.com = wp.vec3(*actuator.model.body_ipos[bodies[0]])
        array64 = lambda a: wp.array(np.asarray(a, dtype=np.float64), dtype=wp.float64, device=device)
        self.direction = array64([perf.get("native_pwm_directions", {}).get(n, 1.) for n in names])
        tau = [thruster_tau(actuator, n, params) for n in names]
        self.up, self.down = array64([t[0] for t in tau]), array64([t[1] for t in tau])
        self.scale = array64([actuator.thruster_direct_scale.get(n, 1.) for n in names])
        self.low, self.high = array64(actuator.ctrlrange[:, 0]), array64(actuator.ctrlrange[:, 1])
        self.spin = wp.array(np.array([actuator.prop_spin_sign.get(n, 1.) for n in names], np.float32), dtype=wp.float32, device=device)
        yaw = [actuator.yaw_torque_thruster_scales.get(n, actuator.yaw_torque_scale) - 1. if n in actuator.yaw_thrusters else 0. for n in names]
        self.yaw = wp.array(np.asarray(yaw, np.float32), dtype=wp.float32, device=device)
        self.params = params
        self.air, self.half, self.water_z = actuator.thruster_air_force_scale, actuator.thruster_immersion_half_height_m, actuator.water_surface_z
        self.linear = int(actuator.buoyancy_model.strip().lower() == "linear")
        shape = (self.worlds, self.nu)
        self.rpm, self.drive, self.amps, self.power, self.force = [wp.zeros(shape, dtype=wp.float32, device=device) for _ in range(5)]
        self.invalid = wp.zeros(shape, dtype=int, device=device)
        self.reaction_world = wp.zeros(self.worlds, dtype=wp.vec3, device=device)

    def launch(self, state, control, targets, motor_dt, currents):
        """Enqueue device kernels; negative dt preserves motor values and rewrites ctrl."""
        p = self.params
        f = p.inflow
        ctrl = control.mujoco.ctrl
        if ctrl.ndim != 1 or ctrl.shape[0] != self.worlds * self.nu:
            raise ValueError("expected flat Newton control array matching worlds and actuator count")
        wp.launch(_update, dim=(self.worlds, self.nu), device=self.device,
                  inputs=[self.ids, state.body_q, state.body_qd, targets, motor_dt, currents, self.voltage,
                          self.grid, self.pwm_grid, self.rpm_surface, self.force_surface, self.current_surface,
                          self.positions, self.axes, self.com, self.direction, self.up, self.down, self.scale,
                          self.low, self.high, self.air, self.half, self.water_z, self.linear, p.command_limit,
                          int(f.enabled), f.reference_speed_mps, f.minimum_reference_speed_mps, f.command_exponent,
                          f.gain_per_advance_ratio, f.minimum_multiplier, f.maximum_multiplier,
                          self.rpm, self.drive, self.amps, self.power, self.force, ctrl, self.invalid])
        wp.launch(_reaction, dim=self.worlds, device=self.device,
                  inputs=[self.ids, state.body_q, self.force, self.axes, self.moments,
                          self.spin, self.yaw, p.reaction_torque_gain, self.reaction_world])
