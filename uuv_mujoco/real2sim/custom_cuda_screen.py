"""Screen imported vehicle profiles using batched reduced-order CUDA dynamics.

The screen uses recorded motor forces and training observations. Final selection
must use native MuJoCo training replays. It never reads holdout recordings.
"""
from __future__ import annotations

import copy
import json
import time
from pathlib import Path

import numpy as np
import warp as wp

from real2sim_fit import DT, POSE_SCALE, RATE_SCALE, _geometry, _motor_wrench, _read_trial, _simulate, _windows
from sim.physics.thruster_voltage import measured_voltage_surface


@wp.kernel
def _rollout(initial: wp.array(dtype=wp.float64), motors: wp.array2d(dtype=wp.float64),
             geometry: wp.array2d(dtype=wp.float64), horizontal: wp.array(dtype=int),
             params: wp.array2d(dtype=wp.float64), inertia: wp.array(dtype=wp.float64),
             com: wp.array(dtype=wp.float64), mass: wp.float64, gravity: wp.float64,
             output: wp.array3d(dtype=wp.float64)):
    world = wp.tid()
    cx, cy, cz = com[0], com[1], com[2]
    u = initial[0] + initial[4] * cz - initial[5] * cy
    v = initial[1] + initial[5] * cx - initial[3] * cz
    w = initial[2] + initial[3] * cy - initial[4] * cx
    p, q, r = wp.float64(initial[3]), wp.float64(initial[4]), wp.float64(initial[5])
    depth, roll, pitch, yaw = wp.float64(initial[6]), wp.float64(initial[7]), wp.float64(initial[8]), wp.float64(initial[9])
    init_down = -wp.sin(pitch) * cx + wp.sin(roll) * wp.cos(pitch) * cy + wp.cos(roll) * wp.cos(pitch) * cz
    weight = mass * gravity
    buoy = weight * (wp.float64(1.0) + params[world, 12] / wp.float64(100.0))
    bx, bz = params[world, 13] / wp.float64(100.0), -params[world, 14] / wp.float64(100.0)
    by = -params[world, params.shape[1] - 2] / wp.float64(100.0)
    pitch_coeff = params[world, params.shape[1] - 1]
    dt = wp.float64(0.02)
    invalid = int(0)
    for t in range(motors.shape[0]):
        if invalid == 0:
            sr, cr, st = wp.sin(roll), wp.cos(roll), wp.sin(pitch)
            ct = wp.max(wp.float64(0.06), wp.cos(pitch))
            dx, dy, dz = -st, sr * ct, cr * ct
            output[world,t,0] = u - (q * cz - r * cy)
            output[world,t,1] = v - (r * cx - p * cz)
            output[world,t,2] = w - (p * cy - q * cx)
            output[world,t,3] = p
            output[world,t,4] = q
            output[world,t,5] = r
            output[world,t,6] = depth - (dx * cx + dy * cy + dz * cz - init_down)
            output[world,t,7] = roll
            output[world,t,8] = pitch
            output[world,t,9] = yaw
            fx, fy, fz = wp.float64(0.0), wp.float64(0.0), wp.float64(0.0)
            mx, my, mz = wp.float64(0.0), wp.float64(0.0), wp.float64(0.0)
            for m in range(motors.shape[1]):
                force = motors[t,m] * params[world,16+m]
                fx += force * geometry[m,0]
                fy += force * geometry[m,1]
                fz += force * geometry[m,2]
                mx += force * geometry[m,3]
                my += force * geometry[m,4]
                yaw_scale = wp.float64(1.0)
                if horizontal[m] != 0:
                    yaw_scale = params[world,15]
                mz += force * geometry[m,5] * yaw_scale
            net = weight - buoy
            un = u + dt * ((fx + net * dx) / mass - q*w + r*v)
            vn = v + dt * ((fy + net * dy) / mass - r*u + p*w)
            wn = w + dt * ((fz + net * dz) / mass - p*v + q*u)
            pn = p + dt * ((mx + buoy*(bz*dy-by*dz) + (inertia[1]-inertia[2])*q*r)/inertia[0])
            qn = q + dt * ((my - buoy*(bz*dx-bx*dz) - pitch_coeff*u*wp.abs(u)
                            + (inertia[2]-inertia[0])*p*r)/inertia[1])
            rn = r + dt * ((mz - buoy*(bx*dy-by*dx) + (inertia[0]-inertia[1])*p*q)/inertia[2])
            un /= wp.float64(1.0) + dt*(params[world,0]+params[world,6]*wp.abs(u))/mass
            vn /= wp.float64(1.0) + dt*(params[world,1]+params[world,7]*wp.abs(v))/mass
            wn /= wp.float64(1.0) + dt*(params[world,2]+params[world,8]*wp.abs(w))/mass
            pn /= wp.float64(1.0) + dt*(params[world,3]+params[world,9]*wp.abs(p))/inertia[0]
            qn /= wp.float64(1.0) + dt*(params[world,4]+params[world,10]*wp.abs(q))/inertia[1]
            rn /= wp.float64(1.0) + dt*(params[world,5]+params[world,11]*wp.abs(r))/inertia[2]
            depth += dt*(u*dx+v*dy+w*dz)
            yaw_rate = (sr*q+cr*r)/ct
            roll += dt*(p+st*yaw_rate)
            pitch += dt*(cr*q-sr*r)
            yaw += dt*yaw_rate
            u, v, w, p, q, r = un, vn, wn, pn, qn, rn
            if (wp.max(wp.max(wp.max(wp.abs(u),wp.abs(v)),wp.max(wp.abs(w),wp.abs(p))),
                       wp.max(wp.abs(q),wp.abs(r))) > wp.float64(6.0)
                    or wp.abs(pitch) > wp.float64(1.50) or wp.abs(depth-initial[6]) > wp.float64(35.0)):
                invalid = 1
        else:
            for j in range(10):
                output[world,t,j] = output[world,t-1,j]


def parameters(profile, names):
    gains = profile.get('thruster_direct_gain_scales', {})
    return np.asarray([*profile.get('linear_damping_linear', [0]*3),
                       *profile.get('linear_damping_angular', [0]*3),
                       *profile.get('quadratic_damping_linear', [0]*3),
                       *profile.get('quadratic_damping_angular', [0]*3),
                       (profile.get('buoyancy_scale', 1)-1)*100,
                       profile.get('cob_x_offset', 0)*100, profile.get('cob_z_offset', .02)*100,
                       profile.get('yaw_torque_scale', 1), *[gains.get(n, 1) for n in names],
                       profile.get('cob_y_offset', 0)*100, profile.get('hydro_pitch_moment_coeff', 0)], dtype=np.float64)


def variants(profile, names):
    """Create bounded, reversible local variations of the fitted coefficients."""
    base = parameters(profile, names)
    options = [('base', base.copy())]
    # Coarse least squares already fits all coefficients. Screen adjacent gains,
    # yaw torque and individual linear damping to find native-replay candidates.
    for index in [*range(6), 15, *range(16, 16+len(names))]:
        for direction in (-1, 1):
            values = base.copy()
            bounds = (0., [100, 140, 180, 5, 5, 8][index]) if index < 6 else ((.2, 1.6) if index == 15 else (.55, 1.45))
            span = .1 * max(abs(values[index]), .1)
            values[index] = np.clip(values[index] + direction * span, *bounds)
            if values[index] != base[index]:
                options.append((f'p{index}_{'up' if direction > 0 else 'down'}', values))
    return options


def profile_from_parameters(profile, names, values):
    result = copy.deepcopy(profile)
    result.update(linear_damping_linear=values[:3].tolist(), linear_damping_angular=values[3:6].tolist(),
                  yaw_torque_scale=float(values[15]),
                  thruster_direct_gain_scales=dict(zip(names, values[16:16+len(names)].tolist(), strict=True)))
    return result


def screen(manifest, scene, profile, performance, trial_dirs):
    """Return two training-screened candidates and reproducibility diagnostics."""
    if not wp.is_cuda_available():
        raise ValueError('CUDA screening requires an available CUDA device')
    thrusters = manifest['thrusters']
    names = [entry['name'] for entry in thrusters]
    geometry, mass, inertia, com = _geometry(Path(scene), thrusters)
    gravity = float(manifest.get('gravity_m_s2', 9.81))
    surface = measured_voltage_surface(json.loads(Path(performance).read_text()), include_rpm=True)
    trials = [_read_trial(Path(path), surface, thrusters) for path in trial_dirs]
    options = variants(profile, names)
    params = np.stack([p for _, p in options])
    device = wp.get_device('cuda:0')
    d_params = wp.array(params, dtype=wp.float64, device=device)
    d_geo = wp.array(geometry, dtype=wp.float64, device=device)
    d_horizontal = wp.array(np.array([t.get('kind', 'horizontal') == 'horizontal' for t in thrusters], dtype=np.int32), dtype=int, device=device)
    d_inertia = wp.array(inertia, dtype=wp.float64, device=device)
    d_com = wp.array(com, dtype=wp.float64, device=device)
    scores = np.zeros(len(options))
    max_difference = 0.
    steps = 0
    elapsed = 0.
    windows = 0
    for measured, motors in trials:
        short = _windows(measured, 8, 8)
        if not short:
            raise ValueError('CUDA screen requires valid training windows')
        for start, stop in short:
            d_init = wp.array(measured[start], dtype=wp.float64, device=device)
            d_motor = wp.array(motors[start:stop], dtype=wp.float64, device=device)
            d_out = wp.empty((len(options), stop-start, 10), dtype=wp.float64, device=device)
            wp.synchronize_device(device)
            begin = time.perf_counter()
            wp.launch(_rollout, len(options), [d_init, d_motor, d_geo, d_horizontal, d_params, d_inertia, d_com,
                                              wp.float64(mass), wp.float64(gravity), d_out], device=device)
            wp.synchronize_device(device)
            elapsed += time.perf_counter()-begin
            out = d_out.numpy()
            if not np.isfinite(out).all():
                raise ValueError('CUDA screen produced nonfinite state')
            actual = measured[start:stop:5]
            valid = np.isfinite(actual)
            errors = (out[:,::5,:] - actual) / np.r_[RATE_SCALE, POSE_SCALE]
            errors[:,:,6:10] *= [.85, .8, .8, .6]
            scores += np.sum(np.where(valid[None,:,:], errors**2, 0), axis=(1,2)) / len(actual) / len(short)
            for index, (_, candidate) in enumerate(options):
                wrench = _motor_wrench(motors[start:stop], geometry, candidate[16:16+len(names)], thrusters,
                                       candidate[15], {})
                expected = _simulate(measured[start], wrench, candidate, mass, inertia, com, gravity=gravity)
                max_difference = max(max_difference, float(np.max(np.abs(expected-out[index]))))
            steps += len(options)*(stop-start)
            windows += 1
    if max_difference > 1.e-5:
        raise ValueError(f'CUDA and CPU coarse trajectories differ by {max_difference:g}')
    ranked = sorted(range(len(options)), key=lambda i: (scores[i], options[i][0]))
    chosen = [i for i in ranked if options[i][0] != 'base'][:2]
    profiles = {f'cuda_{options[i][0]}': profile_from_parameters(profile, names, params[i]) for i in chosen}
    details = dict(method='50 Hz reduced-order CUDA screening, native CPU training selects final profile',
                   device=str(device), motor_order=names, candidates=len(options), windows=windows,
                   vehicle_steps=steps, gpu_wall_s=elapsed, gpu_vehicle_steps_per_s=steps/elapsed,
                   timing_scope='Synchronized CUDA kernel launches, including first-use compilation; excludes input transfer and CPU checks',
                   maximum_cpu_state_difference=max_difference, scores={options[i][0]:float(scores[i]) for i in ranked},
                   selected=list(profiles), training_only=True,
                   limitation='Offline approximation. Native MuJoCo CPU training replays decide the final profile.')
    return profiles, details
