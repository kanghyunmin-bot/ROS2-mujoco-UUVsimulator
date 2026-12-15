"""Screen heave, buoyancy and thrust candidates on CUDA and confirm finalists on CPU.

The CUDA screen uses ideal mounted pressure and body rates rather than the
production sensor filters and latency. Its ranking is provisional. Only the
production CPU training replays select a profile. The optional evaluation
opens regression streams only after the selection has been frozen.
"""
from __future__ import annotations

import argparse
from contextlib import redirect_stdout
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
from datetime import datetime, timezone
import json
import multiprocessing
from pathlib import Path
import sys
import time

import numpy as np
import warp as wp

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'uuv_mujoco'))
sys.path.insert(0, str(ROOT / 'uuv_mujoco/real2sim'))
from physics.newton_cuda_step import NewtonCudaPlant, _finish_step  # noqa: E402
from physics.warp_t200 import _reaction  # noqa: E402
from sim.runtime.fixed_rate_scheduler import FixedRateSimScheduler  # noqa: E402
from sim.runtime.sitl_servo_pwm import packet_commands_from_pwm  # noqa: E402
from tools import calibrate_horizons as cal, refit_heave as fit  # noqa: E402
from tools.score_real2sim import score_windows  # noqa: E402
from tools.vehicle_trial import load_plant  # noqa: E402

NAMES = tuple(f'z{blend:.2f}_b{buoy:+.3f}_v{gain:.1f}'
              for blend in (0., .25, .5) for buoy in (-.005, 0., .005) for gain in (.9, 1., 1.1))
BASELINE = 'z0.00_b+0.000_v1.0'


@wp.kernel
def _inputs(tick: wp.array(dtype=int), commands: wp.array2d(dtype=float),
            elapsed: wp.array(dtype=float), voltage: wp.array(dtype=float),
            target: wp.array2d(dtype=float), motor_dt: wp.array(dtype=float),
            motor_voltage: wp.array(dtype=float)):
    world, motor = wp.tid()
    t = tick[world]
    target[world, motor] = commands[t, motor]
    if motor == 0:
        motor_dt[world] = elapsed[t]
        motor_voltage[world] = voltage[t]


@wp.kernel
def _damping(ids: wp.array(dtype=int), poses: wp.array(dtype=wp.transform),
             twists: wp.array(dtype=wp.spatial_vector), forces: wp.array(dtype=wp.spatial_vector),
             currents: wp.array(dtype=wp.vec3), wet: wp.array(dtype=float),
             coefficients: wp.array2d(dtype=float), heave_scale: float, pitch_coeff: float,
             reference: wp.vec3, cob: wp.vec3, blend: float, torque_scale: float):
    world = wp.tid()
    index = ids[world]
    q = wp.transform_get_rotation(poses[index])
    velocity = wp.quat_rotate_inv(q, wp.spatial_top(twists[index]) - currents[world])
    v = velocity[2]
    delta = (coefficients[world, 0] + coefficients[world, 1] * wp.abs(v)) * v
    f = wp.quat_rotate(q, wp.vec3(0.0, 0.0, -delta * heave_scale * wet[world]))
    pitch = wp.quat_rotate(q, wp.vec3(0.0, pitch_coeff * velocity[0] * wp.abs(velocity[0]), 0.0))
    lift = coefficients[world, 2] * wet[world]
    lever = wp.quat_rotate(q, cob-reference) * (blend * wet[world])
    buoyancy = wp.vec3(0.0, 0.0, lift)
    buoyancy_torque = wp.vec3(lever[1] * lift * torque_scale, -lever[0] * lift * torque_scale, 0.0)
    forces[index] = forces[index] + wp.spatial_vector(f + buoyancy, pitch + buoyancy_torque)


@wp.kernel
def _scale_motors(force: wp.array2d(dtype=float), ratio: wp.array2d(dtype=float),
                  low: wp.array(dtype=wp.float64), high: wp.array(dtype=wp.float64),
                  ctrl: wp.array(dtype=float), adjusted: wp.array2d(dtype=float),
                  saturation: wp.array2d(dtype=int)):
    world, motor = wp.tid()
    value = force[world, motor] * ratio[world, motor]
    if value <= float(low[motor]) or value >= float(high[motor]):
        saturation[world, motor] = 1
    adjusted[world, motor] = value
    ctrl[world * force.shape[1] + motor] = value


@wp.kernel
def _sample(ids: wp.array(dtype=int), poses: wp.array(dtype=wp.transform),
            twists: wp.array(dtype=wp.spatial_vector), ticks: wp.array(dtype=int),
            bar: wp.vec3, output: wp.array3d(dtype=float), contacts: wp.array(dtype=int),
            contact_max: wp.array(dtype=int)):
    world = wp.tid()
    tick = ticks[world] - 1
    index = ids[world]
    contact_max[world] = wp.max(contact_max[world], contacts[0])
    if tick % 20 == 0:
        pose = poses[index]
        q = wp.transform_get_rotation(pose)
        pos = wp.transform_get_translation(pose) + wp.quat_rotate(q, bar)
        angular = wp.quat_rotate_inv(q, wp.spatial_bottom(twists[index]))
        j = tick // 20
        output[world, j, 0] = -pos[2]
        output[world, j, 1] = angular[0]
        output[world, j, 2] = angular[1]
        output[world, j, 3] = angular[2]


def candidates():
    """A bounded subset of the existing frozen heave grid."""
    grid = fit.grid()
    result = {}
    for name in NAMES:
        original = 'prior_seeded' if name == BASELINE else name
        profile = deepcopy(grid[original][0])
        result[name] = profile
    # Only parameters modeled by the offline corrections may vary.
    reference = deepcopy(result[NAMES[0]])
    for key in ('linear_damping_linear', 'quadratic_damping_linear'):
        reference[key][2] = 0
    reference['buoyancy_scale'] = 0
    for motor in ('ver_lf', 'ver_rf'):
        reference['thruster_direct_gain_scales'][motor] = 0
    for profile in result.values():
        compare = deepcopy(profile)
        for key in ('linear_damping_linear', 'quadratic_damping_linear'):
            compare[key][2] = 0
        compare['buoyancy_scale'] = 0
        for motor in ('ver_lf', 'ver_rf'):
            compare['thruster_direct_gain_scales'][motor] = 0
        if compare != reference:
            raise ValueError('Candidate differences exceed the supported grid')
    return result


def schedule(rc, battery, t0, names, raw_map, signs, scale, *, duration=10., dt=.001, hz=80.):
    """Build the same received PWM and ESC voltage trajectory for every world."""
    if not np.isclose(dt, .001) or duration <= 0:
        raise ValueError('Expected 1 ms replay and positive duration')
    n = round(duration / dt)
    ticks = np.arange(n, dtype=np.float64) * dt
    indices = np.searchsorted(rc[:, 0], t0 + ticks, side='right') - 1
    if np.any(indices < 0) or np.any(t0 + ticks - rc[indices, 0] > .25):
        raise ValueError('Missing causal recorded PWM')
    if battery[0, 0] > t0 or battery[-1, 0] < t0 + ticks[-1]:
        raise ValueError('Battery does not cover the window')
    volts = np.interp(t0 + ticks, battery[:, 0], battery[:, 1]).astype(np.float32)
    values = np.empty((n, len(names)), np.float32)
    for index in np.unique(indices):
        mapping = packet_commands_from_pwm(all_thruster_names=names, raw_map=raw_map,
                                           servo_signs=signs, pwm_values=rc[index, 1:].astype(int))
        values[indices == index] = [np.clip(mapping[name] * scale, -1., 1.) for name in names]
    scheduler = FixedRateSimScheduler(dt=1. / hz)
    elapsed = np.full(n, -1., np.float32)
    for tick, t in enumerate(ticks):
        due, delta = scheduler.due(t, dt)
        if due:
            elapsed[tick] = delta
    return values, elapsed, volts


def _setup(streams, t0, profile_path, worlds):
    import mujoco
    import newton
    from replay_recorded_pwm_plant import RUNTIME

    att, pressure = streams['attitude'], streams['pressure2']
    seed = cal.replay._last(att, t0)
    depth = (cal.replay._last(pressure, t0)[0] - cal.replay.SURFACE_PA)/(cal.replay.RHO*cal.replay.G)
    if not .15 < depth < 7.75:
        raise ValueError('Pressure outside replay tank')
    velocity = fit.heave_velocity(streams, t0)
    scene = RUNTIME/'scenes/bluerov2_dfki_scene.xml'
    args = ['--engine', 'mujoco', '--headless', '--vehicle', 'bluerov2_standard',
            '--scene', str(scene), '--profile', 'offline_candidate', '--profile-file', str(profile_path),
            '--pwm-layout', 'dfki', '--initial-bar30-depth-m', str(depth),
            '--initial-rpy-rad', *map(np.format_float_positional, seed[:3]), '--hold-initial-depth-until-release',
            '--release-angular-velocity-body', *map(np.format_float_positional, seed[3:]),
            '--release-linear-velocity-body', *map(np.format_float_positional, velocity)]
    _, initial, _, setup, _, _ = load_plant(args)
    if not initial.initial_depth_runtime.release('GPU calibration screen'):
        raise RuntimeError('Unable to release initial state')
    model, data = initial.model, initial.data
    plant = NewtonCudaPlant(model, scene, setup.physics, worlds=worlds, mirror=False)
    if not np.isclose(plant.dt, .001):
        raise ValueError('Expected 1 ms physical step')
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, data.qpos[3:7])
    rotation = matrix.reshape(3, 3)
    omega = rotation @ data.qvel[3:6]
    q = np.r_[data.qpos[:3], data.qpos[4:7], data.qpos[3], data.qpos[7:]].astype(np.float32)
    v = np.r_[data.qvel[:3] + np.cross(omega, rotation @ plant.com), omega, data.qvel[6:]].astype(np.float32)
    for state in plant.states:
        state.joint_q.assign(np.tile(q, worlds))
        state.joint_qd.assign(np.tile(v, worlds))
        newton.eval_fk(plant.rigid, state.joint_q, state.joint_qd, state)
    plant.data.qacc_warmstart.zero_()
    servo = setup.physics.sitl_servo_runtime
    actuator = setup.physics.thruster_actuator_runtime
    names = sorted(actuator.actuator_ids, key=actuator.actuator_ids.get)
    bar = model.site('bar30_site').pos.copy()
    return plant, servo, names, bar


def gpu_window(streams, t0, profile_path, profiles, *, duration=10.):
    """Replay one actual input window on separate CUDA worlds."""
    from physics.thruster_mapping import BLUEROV2_DFKI_SERVO_SIGNS, BLUEROV2_SERVO_MAP
    n = len(profiles)
    plant, servo, names, bar = _setup(streams, t0, profile_path, n)
    if tuple(servo.raw_map) != BLUEROV2_SERVO_MAP or tuple(servo.servo_signs) != BLUEROV2_DFKI_SERVO_SIGNS:
        raise ValueError('Unexpected servo mapping')
    command, interval, voltage = schedule(streams['rc-out'], streams['battery'], t0, names,
                                           servo.raw_map, servo.servo_signs, servo.scale,
                                           duration=duration, dt=plant.dt)
    if np.any((voltage < 10.) | (voltage > 20.)):
        raise ValueError('Recorded voltage lies outside measured thrust table')
    base = profiles[0]
    if plant.hull.geometry is not None or not np.isclose(plant.hull.slope, 1.):
        raise ValueError('Offline buoyancy correction requires simple, unscaled immersion')
    delta = np.array([[p['linear_damping_linear'][2] - base['linear_damping_linear'][2],
                       p['quadratic_damping_linear'][2] - base['quadratic_damping_linear'][2],
                       plant.hull.lift * (p['buoyancy_scale'] / base['buoyancy_scale'] - 1.)]
                      for p in profiles], dtype=np.float32)
    ratio = np.array([[p['thruster_direct_gain_scales'][name] / base['thruster_direct_gain_scales'][name]
                       for name in names] for p in profiles], dtype=np.float32)
    arrays = [wp.array(command, dtype=float, device=plant.device), wp.array(interval, dtype=float, device=plant.device),
              wp.array(voltage, dtype=float, device=plant.device), wp.array(delta, dtype=float, device=plant.device),
              wp.array(ratio, dtype=float, device=plant.device)]
    adjusted = wp.zeros((n, 6), dtype=float, device=plant.device)
    saturation = wp.zeros((n, 6), dtype=int, device=plant.device)
    sample = wp.zeros((n, (len(command) + 19)//20, 4), dtype=float, device=plant.device)
    contacts = wp.zeros(n, dtype=int, device=plant.device)
    graphs = {}
    def enqueue(index):
        src, dst = plant.states[index], plant.states[1-index]
        src.clear_forces()
        wp.launch(_inputs, (n, 6), device=plant.device, inputs=[plant.ticks, *arrays[:3], plant.targets,
                                                               plant.motor_dt, plant.motors.voltage])
        plant.motors.launch(src, plant.control, plant.targets, plant.motor_dt, plant.hull.currents)
        wp.launch(_scale_motors, (n, 6), device=plant.device,
                  inputs=[plant.motors.force, arrays[4], plant.motors.low, plant.motors.high,
                          plant.control.mujoco.ctrl, adjusted, saturation])
        wp.launch(_reaction, n, device=plant.device, inputs=[plant.motors.ids, src.body_q, adjusted,
                  plant.motors.axes, plant.motors.moments, plant.motors.spin, plant.motors.yaw,
                  plant.motors.params.reaction_torque_gain, plant.motors.reaction_world])
        plant.hull.launch(src, plant.motors.reaction_world)
        wp.launch(_damping, n, device=plant.device, inputs=[plant.hull.ids, src.body_q, src.body_qd, src.body_f,
                  plant.hull.currents, plant.hull.fractions, arrays[3], plant.hull.heave_scale,
                  float(base.get("hydro_pitch_moment_coeff", 0.0)), plant.hull.reference,
                  plant.hull.cob, plant.hull.blend, plant.hull.torque_scale])
        plant.solver.step(src, dst, plant.control, None, plant.dt)
        wp.launch(_finish_step, n, device=plant.device, inputs=[plant.ticks, plant.motor_dt, plant.data.time,
                  plant.dt, plant.data.overflow, plant.errors])
        wp.launch(_sample, n, device=plant.device, inputs=[plant.hull.ids, dst.body_q, dst.body_qd, plant.ticks,
                  wp.vec3(*bar), sample, plant.data.nacon, contacts])
    # Warm kernels without consuming or altering actual trial state by capturing only.
    for index in (0, 1):
        with wp.ScopedCapture(device=plant.device) as capture:
            enqueue(index)
        graphs[index] = capture.graph
    wp.synchronize_device(plant.device)
    before = time.perf_counter()
    for tick in range(len(command)):
        wp.capture_launch(graphs[tick % 2])
    wp.synchronize_device(plant.device)
    elapsed = time.perf_counter() - before
    observed = sample.numpy()
    if (not np.isfinite(observed).all() or np.any(plant.errors.numpy()) or np.any(plant.motors.invalid.numpy())
            or np.any(contacts.numpy()) or np.any(saturation.numpy()) or not np.all(plant.ticks.numpy() == len(command))):
        raise RuntimeError(f'Invalid GPU trial: finite={np.isfinite(observed).all()}, errors={plant.errors.numpy()}, motor={plant.motors.invalid.numpy()}, contacts={contacts.numpy()}, saturation={saturation.numpy()}, depth={observed[:, -1, 0]}, ticks={plant.ticks.numpy()}, expected={len(command)}')
    return observed, elapsed


def screen_metrics(samples, streams, t0):
    """Score ideal mounted depth and body gyro against measured DFKI samples."""
    times = .001 + np.arange(len(samples))*.020
    if len(samples) < 500:
        raise ValueError('Need a full 10 s screening window')
    rates = samples[:, 1:4] - np.column_stack([np.interp(t0 + times, streams['attitude'][:, 0],
                                                          streams['attitude'][:, k]) for k in (4, 5, 6)])
    pt = times[::5]
    actual_depth = (np.interp(t0 + pt, streams['pressure2'][:, 0], streams['pressure2'][:, 1])
                    - cal.replay.SURFACE_PA) / (cal.replay.RHO * cal.replay.G)
    depth_error = samples[::5, 0] - actual_depth
    pressure = np.column_stack([pt, depth_error * cal.replay.RHO * cal.replay.G])
    gyro = np.column_stack([times, rates])
    return cal.horizon_metrics(pressure, gyro)


def _cpu_task(args):
    bags, root, name, trial, seeded = args
    fit.setup_environment()
    logs = root.parent / f"{root.name}-logs" / name
    logs.mkdir(parents=True, exist_ok=True)
    with (logs / f"{trial}.log").open("x") as log, redirect_stdout(log):
        return name, fit.trial_windows(bags, root, name, trial, seeded, "newton-mujoco", True)


def _cpu_windows(bags, root, models, trials, workers):
    """Use spawned processes after CUDA initialization. Keep time ordering deterministic."""
    tasks = [(bags, root, name, trial, seeded) for name, seeded in models.items() for trial in trials]
    records = {name: [] for name in models}
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context("spawn")) as pool:
        for name, rows in pool.map(_cpu_task, tasks):
            records[name].extend(rows)
            print(root.name, name, rows[0]["trial"], flush=True)
    return records


def run(bags, output, workers):
    if not 1 <= workers <= 32:
        raise ValueError('--workers must be between 1 and 32')
    bags, output = bags.resolve(), output.resolve()
    profiles = candidates()
    # Preserve the training-only boundary, including duplicate-PWM detection.
    sources, seen, bag_hashes = {}, set(), set()
    for name in cal.TRAINING:
        folder = bags/name
        src = json.loads((folder/'source.json').read_text())
        digest = src['source_sha256']['rc-out']
        if src['trial'] != name or digest in seen:
            raise ValueError('Training source is mislabelled or duplicated')
        seen.add(digest)
        files = sorted(folder.glob('*.db3'))
        if not files:
            raise ValueError('Expected recorded SQLite bags')
        digests = [cal.sha256(p) for p in files]
        if bag_hashes.intersection(digests) or len(set(digests)) != len(digests):
            raise ValueError('Duplicate training bag content')
        bag_hashes.update(digests)
        sources[name] = dict(source=src, bag_sha256=digests)
    output.mkdir(parents=True, exist_ok=False)
    for name, profile in profiles.items():
        fit.save(output/f'{name}.json', {'offline_candidate': profile})
    screen_profile = deepcopy(profiles[NAMES[0]])
    screen_profile['hydro_pitch_moment_coeff'] = 0.
    fit.save(output/'gpu-screen-base.json', {'offline_candidate': screen_profile})
    fit.setup_environment()
    records = {k: [] for k in profiles}
    total_steps = total_wall = 0
    with (output/'gpu.log').open('w') as log, redirect_stdout(log):
        for trial in cal.TRAINING:
            streams = fit.streams_for(bags/trial)
            first = max(a[0, 0] for a in streams.values())
            end = min(a[-1, 0] for a in streams.values())
            if end-first < 30.:
                raise ValueError('Need three disjoint 10 second windows')
            for index, fraction in enumerate(cal.replay.FRACTIONS):
                start = first + fraction*(end-first)
                samples, wall = gpu_window(streams, start, output/'gpu-screen-base.json', list(profiles.values()))
                total_steps += len(NAMES)*10000
                total_wall += wall
                for world, name in enumerate(NAMES):
                    records[name].append(dict(trial=trial, index=index, start_s=float(start),
                                              horizons=screen_metrics(samples[world], streams, start)))
                print(trial, index, wall, flush=True)
    fit.save(output/'gpu-windows.json', records)
    screen = {name: score_windows(rows, set(cal.TRAINING)) for name, rows in records.items()}
    ranking = sorted(NAMES, key=lambda name: (screen[name]['objective'], name))
    # Include the initial candidate and one GPU finalist. Both are fully scored on CPU.
    finalists = [BASELINE, next(name for name in ranking if name != BASELINE)]
    cpu_rows = _cpu_windows(bags, output / "cpu", dict.fromkeys(finalists, True), cal.TRAINING, workers)
    for rows in cpu_rows.values():
        for row in rows:
            row.pop('step_cost_ms', None)
    fit.save(output/'cpu-windows.json', cpu_rows)
    cpu_scores = {name: score_windows(rows, set(cal.TRAINING)) for name, rows in cpu_rows.items()}
    selected = min(finalists, key=lambda k: (cpu_scores[k]['objective'], k))
    result = dict(created_utc=datetime.now(timezone.utc).isoformat(), selected=selected,
                  profile=str((output/f'{selected}.json').resolve()), training_only=True,
                  deployed=False, trials=list(cal.TRAINING), sources=sources, workers=workers,
                  device='cuda', worlds=len(NAMES), gpu_screen=screen, gpu_ranked=ranking,
                  profile_sha256=cal.sha256(output/f'{selected}.json'),
                  candidates={name: cal.sha256(output/f'{name}.json') for name in profiles},
                  gpu_steps=total_steps, gpu_wall_s=total_wall,
                  gpu_vehicle_steps_per_s=total_steps/total_wall, cpu_confirmation=cpu_scores,
                  initial=BASELINE, cpu_engine='newton-mujoco',
                  gpu_metric='Ideal mounted depth and ideal body angular rates at 50 Hz, depth at 10 Hz',
                  gpu_sensor_approximation=True, gpu_pitch_wrench='Offline device correction matching CPU formula',
                  timestep_s=.001, capture_s={'depth': .1, 'rates': .02},
                  profile_objective_scales={'depth_m': .5, 'body_rates_rad_s': .2},
                  limitation='Screen omits production sensor noise, filtering and latency. It supports '
                             '27 Standard6 heave candidates. Saturated motors and contacts are rejected.',
                  selection='Minimum production-sensor CPU training objective among baseline and GPU finalist')
    fit.save(output/'report.json', result)
    return result


def check_freeze(bags, root):
    """Check the training decision and unchanged inputs before evaluation or replay."""
    def read(name):
        return json.loads((root / name).read_text())

    frozen, report = read("gpu-freeze.json"), read("report.json")
    if (fit.digest(fit.provenance(bags)) != frozen["sources_sha256"]
            or fit.digest(report) != frozen["report_sha256"] or not report["training_only"]):
        raise ValueError("GPU selection or input provenance changed")
    for name, profile in candidates().items():
        if (cal.sha256(root / f"{name}.json") != report["candidates"][name]
                or read(f"{name}.json") != {"offline_candidate": profile}):
            raise ValueError("GPU candidate changed")
    gpu, cpu = read("gpu-windows.json"), read("cpu-windows.json")
    screen = {k: score_windows(rows, set(cal.TRAINING)) for k, rows in gpu.items()}
    ranking = sorted(NAMES, key=lambda k: (screen[k]["objective"], k))
    finalists = {BASELINE, next(name for name in ranking if name != BASELINE)}
    scores = {k: score_windows(rows, set(cal.TRAINING)) for k, rows in cpu.items()}
    selected = min(finalists, key=lambda k: (scores[k]["objective"], k))
    if (set(gpu) != set(NAMES) or screen != report["gpu_screen"] or ranking != report["gpu_ranked"]
            or set(cpu) != finalists or scores != report["cpu_confirmation"] or selected != report["selected"]
            or report["profile_sha256"] != report["candidates"][selected]):
        raise ValueError("GPU screen or CPU training selection mismatch")
    expected = {(r["trial"], r["index"], r["start_s"]) for r in gpu[BASELINE]}
    if len(expected) != 15 or any({(r["trial"], r["index"], r["start_s"]) for r in rows} != expected
                                  for rows in (*gpu.values(), *cpu.values())):
        raise ValueError("Training windows do not match")
    return selected


def evaluate(bags, root, workers):
    """Freeze the CPU-confirmed choice before opening regression observations."""
    from tools import refit_report

    fit.streams_for.cache_clear()
    sources = fit.provenance(bags)
    print("Screening 27 CUDA worlds and confirming two candidates on Newton CPU", flush=True)
    report = run(bags, root, workers)
    if any(report["sources"][t] != sources[t] for t in cal.TRAINING):
        raise ValueError("Training inputs changed during screening")
    fit.save(root / "gpu-freeze.json", dict(report_sha256=fit.digest(report), sources_sha256=fit.digest(sources)))
    selected = check_freeze(bags, root)
    print("Frozen selection", selected, flush=True)
    training = json.loads((root / "cpu-windows.json").read_text())
    summary = {k: dict(**report["cpu_confirmation"][k], contact_steps=sum(r["contact_steps"] for r in rows))
               for k, rows in training.items()}
    profiles = fit.grid()
    names = ("standard", "prior", "prior_seeded", selected)
    for name in names[:-1]:
        fit.save(root / f"{name}.json", {"offline_candidate": profiles[name][0]})
    cal.validate_split(cal.EVALUATION, "regression")
    models = {name: name == selected or profiles[name][1] for name in names}
    records = _cpu_windows(bags, root / "newton-mujoco-regression", models, cal.EVALUATION, workers)
    pooled = {k: cal.aggregate(v) for k, v in records.items()}
    for windows in records.values():
        for row in windows:
            del row["step_cost_ms"]
    result = dict(selected=selected, engine="newton-mujoco", deployed=False, regression_independent=False,
                  freeze_sha256=cal.sha256(root / "gpu-freeze.json"),
                  timing_scope="parallel offline replay only, unsuitable for latency qualification",
                  training=dict(pooled=summary, windows=training),
                  regression=dict(windows=records, pooled=pooled))
    check_freeze(bags, root)
    fit.save(root / "newton-mujoco-results.json", result)
    refit_report.export_comparison(root, root.parent / "comparison", result)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--workers', type=int, default=1)
    args = parser.parse_args()
    try:
        result = run(args.bags, args.output, args.workers)
        print(json.dumps({'selected': result['selected'], 'profile': result['profile'],
                          'report': str(args.output/'report.json')}))
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        parser.exit(1, f'GPU calibration: {exc}\n')


if __name__ == '__main__':
    main()
