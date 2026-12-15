"""Compare causal motor-state initialization on recorded BlueROV2 windows.

The previous yaw search and its data split are frozen before this experiment.
Only training windows decide whether to use recorded pre-window motor history.
The existing regression recordings have previously been analyzed.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
import json
import multiprocessing
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools import yaw_refit as yaw


def seed_motor_history(actuator, servo, streams, start, *, period=.0125, lookback=1.0):
    """Integrate PWM and voltage available before the start; return history length [s]."""
    from sim.physics.thruster_voltage import select_supply_voltage
    from sim.runtime.sitl_servo_pwm import packet_commands_from_pwm
    from sim.runtime.thruster_actuator_command import update_thruster_state
    from sim.runtime.thruster_actuator_params import global_thruster_update_params

    if not np.isfinite([start, period, lookback]).all() or not 0 < period <= lookback:
        raise ValueError('Invalid replay time or history interval')
    rc, battery = streams['rc-out'], streams['battery']
    for data, columns in ((rc, len(servo.raw_map) + 1), (battery, 2)):
        if (data.ndim != 2 or data.shape[1] < columns or len(data) < 2
                or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0.)):
            raise ValueError('Expected finite, ordered PWM and voltage streams')
    begin = max(start - lookback, rc[0, 0], battery[0, 0])
    duration = start - begin
    if duration < .8:
        return 0.
    params = global_thruster_update_params(actuator)
    # Choose complete intervals that end before the replay start.
    n = int(np.floor(duration / period + 1e-9))
    begin = start - n * period
    if begin < max(rc[0, 0], battery[0, 0]):
        n -= 1
        begin = start - n * period
    if n * period < .8:
        return 0.
    for i in range(n):
        time = begin + i * period
        values = yaw.fit.cal.replay._last(rc, time)
        voltage = float(yaw.fit.cal.replay._last(battery, time)[0])
        select_supply_voltage(actuator.perf_cfg, voltage)
        commands = packet_commands_from_pwm(all_thruster_names=servo.all_thruster_names,
            raw_map=servo.raw_map, servo_signs=servo.servo_signs, pwm_values=values.astype(int))
        for name in actuator.all_thruster_names:
            actuator.target[name] = float(np.clip(commands[name] * servo.scale, -1., 1.))
            update_thruster_state(actuator, name, period, params)
    return n * period


def cad_profile(experiment):
    """Use frozen fit parameters with the BlueROV2 CAD contacts and displacement."""
    profile = json.loads((experiment / 'baseline.json').read_text())
    profile['offline_candidate']['displacement_source'] = 'bluerov2_cad'
    return profile


def replay_window(streams, start, folder, profile, mode, log, duration):
    fit = yaw.fit
    original = fit.cal.replay.create_runtime
    history = []
    poses = []

    def create(args):
        runtime = list(original(args))
        initial, setup = runtime[1], runtime[3]
        hydro = setup.physics.underwater_wrench_runtime.hydrodynamics
        if hydro.displacement_hull is None or initial.model.geom('cad_float_port_fore').id < 0:
            raise ValueError('Expected the BlueROV2 CAD plant')

        def seed():
            history.append(seed_motor_history(setup.physics.thruster_actuator_runtime,
                                              setup.physics.sitl_servo_runtime, streams, start))

        if mode == 'seeded':
            initial.initial_depth_runtime.release_actuator_seed = seed
        return runtime

    with log.open('x') as stream, redirect_stdout(stream), patch.object(
            fit.cal.replay, 'DURATION', duration), patch.object(fit.cal.replay, 'create_runtime', create):
        row = fit.cal.run_window(streams, start, folder, profile, 'newton-mujoco',
                                 velocity_body=fit.heave_velocity(streams, start), pose_samples=poses)
    if mode == 'seeded' and len(history) != 1:
        raise RuntimeError('Expected one causal initialization')
    angles = fit.attitude_errors(poses, streams['attitude'], start)
    if not len(angles) or angles[-1, 0] < duration - .011:
        raise ValueError('Incomplete attitude trace')
    np.savetxt(folder / 'attitude.csv', angles, delimiter=',', comments='',
               header='t_s,roll_rad,pitch_rad,yaw_rad,geodesic_rad')
    row.pop('step_cost_ms', None)
    row['history_s'] = history[0] if history else 0.
    return row, angles


def task(args):
    bags, output, trial, profile, mode = args
    fit = yaw.fit
    fit.setup_environment()
    streams = fit.streams_for(bags / trial)
    first = max(a[0, 0] for a in streams.values())
    end = min(a[-1, 0] for a in streams.values())
    root = output / mode / trial
    root.mkdir(parents=True, exist_ok=False)
    rows = []
    for index, fraction in enumerate(fit.cal.replay.FRACTIONS):
        start = first + fraction * (end - first)
        row, angles = replay_window(streams, start, root / str(index), profile, mode, root / f'{index}.log', 10.)
        row['yaw'] = {}
        for horizon in yaw.HORIZONS:
            values = angles[angles[:, 0] <= horizon + 1e-8, 3]
            row['yaw'][str(horizon)] = dict(n=len(values), rmse=[float(np.sqrt(np.mean(values**2)))])
        row.update(trial=trial, index=index)
        rows.append(row)
    return mode, trial, rows


def split(bags, output, trials, profile, workers):
    records = {'baseline': [], 'seeded': []}
    tasks = [(bags, output, trial, profile, mode) for mode in records for trial in trials]
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        for mode, name, rows in pool.map(task, tasks):
            records[mode].extend(rows)
            print('completed', output.name, mode, name, flush=True)
    yaw.validate_windows(records, trials)
    return records


def training_scores(records):
    if set(records) != {'baseline', 'seeded'}:
        raise ValueError('Expected matched baseline and initialized training evidence')
    yaw.validate_windows(records, yaw.fit.cal.TRAINING)
    return {k: yaw.score(v) for k, v in records.items()}


def run(bags, prior, experiment, output, workers):
    """Freeze the training comparison before loading any regression streams."""
    bags, prior, experiment, output = [p.resolve() for p in (bags, prior, experiment, output)]
    if not 1 <= workers <= 6 or any(output.is_relative_to(p) for p in (bags, prior, experiment)):
        raise ValueError('Use 1 to 6 workers and a new output outside inputs')
    yaw.check_freeze(bags, prior, experiment)
    prior_freeze = json.loads((experiment / 'freeze.json').read_text())
    output.mkdir(parents=True, exist_ok=False)
    profile = output / 'cad.json'
    yaw.fit.save(profile, cad_profile(experiment))
    training = split(bags, output / 'training', yaw.fit.cal.TRAINING, profile, workers)
    scores = training_scores(training)
    selected = yaw.choose(scores)
    contract = dict(source_freeze_sha256=yaw.fit.cal.sha256(experiment / 'freeze.json'),
                    profile_sha256=yaw.fit.cal.sha256(profile), train=list(yaw.fit.cal.TRAINING),
                    evaluation=list(yaw.fit.cal.EVALUATION), lookback_s=1., min_history_s=.8,
                    period_s=.0125, prehistory='causal zero-order PWM and voltage',
                    baseline='zero rotor state', unobserved=['surge position','sway position','velocity'],
                    regression_independent=False, deployed=False)
    frozen = dict(contract=contract, selected=selected, training_scores=scores,
                  training_hash=yaw.fit.digest(training))
    yaw.fit.save(output / 'training.json', training)
    yaw.fit.save(output / 'freeze.json', frozen)
    print('Frozen training choice', selected, flush=True)
    if yaw.check_freeze(bags, prior, experiment) != prior_freeze['selected'] or yaw.fit.cal.sha256(profile) != contract['profile_sha256']:
        raise ValueError('Prior changed')
    evaluation = split(bags, output / 'evaluation', yaw.fit.cal.EVALUATION, profile, workers)
    metrics = yaw.summarize(evaluation, output / 'evaluation')
    if (yaw.check_freeze(bags, prior, experiment) != prior_freeze['selected']
            or yaw.fit.cal.sha256(profile) != contract['profile_sha256']
            or json.loads((output / 'freeze.json').read_text()) != frozen):
        raise ValueError('Frozen training state changed during evaluation')
    result = dict(selected=selected, training_scores=scores, regression_independent=False,
                  deployed=False, freeze_sha256=yaw.fit.cal.sha256(output / 'freeze.json'),
                  evaluation=metrics, evaluation_windows=evaluation)
    yaw.fit.save(output / 'result.json', result)
    print(json.dumps(result['evaluation'], indent=2), flush=True)
    return result


def long_task(args):
    bags, destination, trial, profile, mode = args
    fit = yaw.fit
    fit.setup_environment()
    streams = fit.streams_for(bags / trial)
    first = max(a[0, 0] for a in streams.values())
    start = first + 1.
    if min(a[-1, 0] for a in streams.values()) - start < 30.25:
        raise ValueError(f'Insufficient 30 s coverage for {trial}')
    folder = destination / mode / trial
    folder.parent.mkdir(parents=True, exist_ok=True)
    log = destination / f'{mode}-{trial}.log'
    row, _ = replay_window(streams, start, folder, profile, mode, log, 30.)
    if mode == 'seeded' and row['history_s'] < .8:
        raise ValueError('The 30 s seeded window needs observed prior history')
    row.update(trial=trial, index=0)
    return mode, row


def long_metrics(destination, records):
    metrics = {}
    for mode, rows in records.items():
        signals = {k: [] for k in ('roll_rad','pitch_rad','yaw_rad','roll_rate_rad_s',
                                   'pitch_rate_rad_s','yaw_rate_rad_s','relative_depth_m')}
        for row in rows:
            folder = destination / mode / row['trial']
            attitude = np.loadtxt(folder / 'attitude.csv', delimiter=',', skiprows=1, ndmin=2)
            rates = np.loadtxt(folder / 'rates.csv', delimiter=',', skiprows=1, ndmin=2)
            pressure = np.loadtxt(folder / 'pressure.csv', delimiter=',', skiprows=1, ndmin=2)
            for i, axis in enumerate(('roll', 'pitch', 'yaw')):
                signals[axis+'_rad'].extend(attitude[:, i+1])
                signals[axis+'_rate_rad_s'].extend(rates[:, i+1])
            signals['relative_depth_m'].extend((pressure[:, 1]-pressure[0, 1]) /
                                               (yaw.fit.cal.replay.RHO*yaw.fit.cal.replay.G))
        metrics[mode] = {key: dict(n=len(v), rmse=float(np.sqrt(np.mean(np.square(v)))),
                                   bias=float(np.mean(v)), abs_p95=float(np.percentile(np.abs(v), 95)))
                         for key, v in signals.items()}
    return metrics


def long_check(bags, prior, experiment, output, workers):
    """Compare the frozen method on paired later 30 s evaluation windows."""
    bags, prior, experiment, output = [p.resolve() for p in (bags, prior, experiment, output)]
    if not 1 <= workers <= 6:
        raise ValueError('Choose 1 to 6 workers')
    yaw.check_freeze(bags, prior, experiment)
    frozen_path = output / 'freeze.json'
    frozen = json.loads(frozen_path.read_text())
    freeze_hash = yaw.fit.cal.sha256(frozen_path)
    profile = output / 'cad.json'
    training = json.loads((output / 'training.json').read_text())
    if (frozen['contract']['source_freeze_sha256'] != yaw.fit.cal.sha256(experiment / 'freeze.json')
            or frozen['contract']['profile_sha256'] != yaw.fit.cal.sha256(profile)
            or json.loads(profile.read_text()) != cad_profile(experiment)
            or frozen['training_scores'] != training_scores(training)
            or frozen['training_hash'] != yaw.fit.digest(training)
            or yaw.choose(frozen['training_scores']) != frozen['selected']):
        raise ValueError('Frozen training evidence changed')
    destination = output / 'long-30s-later'
    destination.mkdir(exist_ok=False)
    tasks = [(bags, destination, trial, profile, mode)
             for mode in ('baseline','seeded') for trial in yaw.fit.cal.EVALUATION]
    records = {k: [] for k in ('baseline','seeded')}
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        for mode, row in pool.map(long_task, tasks):
            records[mode].append(row)
            print('long', mode, row['trial'], flush=True)
    reference = None
    for rows in records.values():
        identities = {(r['trial'], r['start_s']) for r in rows}
        if len(identities) != 4 or {t for t, _ in identities} != set(yaw.fit.cal.EVALUATION):
            raise ValueError('Incomplete later windows')
        if reference is not None and identities != reference:
            raise ValueError('Later window starts differ')
        reference = identities
    yaw.check_freeze(bags, prior, experiment)
    if (yaw.fit.cal.sha256(frozen_path) != freeze_hash
            or yaw.fit.cal.sha256(profile) != frozen['contract']['profile_sha256']):
        raise ValueError('Training selection changed during 30 s evaluation')
    result = dict(selected=frozen['selected'], duration_s=30., start='common channel start + 1 s',
                  metrics=long_metrics(destination, records), windows=records,
                  contact_steps={k: sum(r['contact_steps'] for r in v) for k,v in records.items()},
                  unobserved=['surge position', 'sway position', 'linear velocity'],
                  freeze_sha256=freeze_hash, regression_independent=False, deployed=False)
    yaw.fit.save(destination / 'result.json', result)
    print(json.dumps(result['metrics'], indent=2), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path)
    parser.add_argument('prior', type=Path)
    parser.add_argument('experiment', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--long-check', action='store_true')
    args = parser.parse_args()
    if args.long_check:
        long_check(args.bags, args.prior, args.experiment, args.output, args.workers)
    else:
        run(args.bags, args.prior, args.experiment, args.output, args.workers)


if __name__ == '__main__':
    main()
