"""Opt-in training-only yaw grid with a locked depth safeguard and CPU replay.

The DFKI evaluation recordings have previously been analyzed. This tool does
not deploy its result, establish parameter identifiability or claim real-time
performance. It uses the existing pressure-derived initial vertical velocity.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from copy import deepcopy
import csv
import json
import math
import multiprocessing
from pathlib import Path

import numpy as np

from tools import refit_heave as fit
from tools import refit_report

HORIZONS = (1, 3, 5, 10)


def candidates(base):
    """Return a bounded 3 by 3 grid around the frozen heave profile."""
    if base.get('yaw_torque_thruster_scales'):
        raise ValueError('Yaw torque overrides must be absent for this global-scale grid')
    torque_value = float(base['yaw_torque_scale'])
    yaw_damping = float(base['linear_damping_angular'][2])
    if (not math.isfinite(torque_value) or not 0 < torque_value <= 4.
            or not math.isfinite(yaw_damping) or yaw_damping <= 0):
        raise ValueError('Expected positive finite yaw damping and a yaw torque scale in (0, 4]')
    values = {}
    for torque in (0.75, 1.0, 1.25):
        for damping in (0.5, 1.0, 1.5):
            profile = deepcopy(base)
            profile['yaw_torque_scale'] *= torque
            profile['linear_damping_angular'][2] *= damping
            name = 'baseline' if torque == damping == 1.0 else f't{torque:.2f}_d{damping:.2f}'
            values[name] = profile
    return values


def score(rows):
    """Pool yaw angles, yaw rates and relative depth on matching time horizons."""
    if len(rows) != 15:
        raise ValueError('Expected 15 training windows')
    result = {}
    for horizon in HORIZONS:
        key = str(horizon)
        angles = [r['yaw'][key] for r in rows]
        rates = [r['horizons'][key]['rates_rad_s'] for r in rows]
        depths = [r['horizons'][key]['relative_depth_m'] for r in rows]
        def pool(data, index):
            if any(type(x['n']) is not int or x['n'] <= 0 or len(x['rmse']) <= index
                   or not math.isfinite(x['rmse'][index]) or x['rmse'][index] < 0 for x in data):
                raise ValueError('Invalid training metric')
            n = sum(x['n'] for x in data)
            return math.sqrt(sum(x['n'] * x['rmse'][index] ** 2 for x in data) / n)
        result[key] = dict(yaw_rad=pool(angles, 0), yaw_rate_rad_s=pool(rates, 2),
                           depth_m=pool(depths, 0))
    objective = sum((v['yaw_rad'] ** 2 + (v['yaw_rate_rad_s'] / .2) ** 2) / 2
                    for v in result.values()) / len(result)
    return dict(horizons=result, objective=objective, contacts=sum(r['contact_steps'] for r in rows))


def choose(scores):
    """Reject contacts and training depth RMSE above 105% of the baseline."""
    if 'baseline' not in scores or not scores:
        raise ValueError('Missing baseline')
    baseline = scores['baseline']
    if baseline['contacts']:
        raise ValueError('Baseline contact requires review')
    feasible = [k for k, v in scores.items() if not v['contacts'] and all(
        v['horizons'][str(h)]['depth_m'] <= baseline['horizons'][str(h)]['depth_m'] * 1.05 + 1e-12
        for h in HORIZONS)]
    if not feasible or any(not math.isfinite(scores[k]['objective']) for k in scores):
        raise ValueError('No finite feasible candidate')
    return min(feasible, key=lambda k: (scores[k]['objective'], k != 'baseline', k))


def _task(args):
    bags, root, name, trial = args
    fit.setup_environment()
    logs = root.parent / 'logs' / name
    logs.mkdir(parents=True, exist_ok=True)
    with (logs / f'{root.name}-{trial}.log').open('x') as log, redirect_stdout(log):
        rows = fit.trial_windows(bags, root, name, trial, True, 'newton-mujoco', True)
    for row in rows:
        path = root / name / trial / str(row['index']) / 'attitude.csv'
        data = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
        row['yaw'] = {}
        for h in HORIZONS:
            values = data[data[:, 0] <= h + 1e-8, 3]
            if len(values) < 10:
                raise ValueError('Incomplete attitude trace')
            row['yaw'][str(h)] = dict(n=len(values), rmse=[float(np.sqrt(np.mean(values ** 2)))])
        row.pop('step_cost_ms', None)
    return name, rows


def validate_windows(records, trials):
    expected = {(trial, i) for trial in trials for i in range(3)}
    reference = None
    for rows in records.values():
        identities = [(r['trial'], r['index'], r['start_s']) for r in rows]
        if (len(identities) != len(expected)
                or {(t, i) for t, i, _ in identities} != expected
                or any(not math.isfinite(t) for _, _, t in identities)):
            raise ValueError('Missing or duplicate window')
        if reference is None:
            reference = sorted(identities)
        elif reference != sorted(identities):
            raise ValueError('Candidates use different window starts')


def windows(bags, root, names, trials, workers):
    results = {name: [] for name in names}
    tasks = [(bags, root, name, trial) for name in names for trial in trials]
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        for name, rows in pool.map(_task, tasks):
            results[name].extend(rows)
            print(root.name, name, rows[0]['trial'], flush=True)
    validate_windows(results, trials)
    return results


def check_freeze(bags, source, output):
    read = lambda name: json.loads((output / name).read_text())
    contract, rows, frozen = read('contract.json'), read('training.json'), read('freeze.json')
    if (contract['sources'] != fit.provenance(bags)
            or fit.check_freeze(bags, source) != contract['prior_selection']
            or fit.digest(contract) != frozen['contract_sha256']
            or fit.digest(rows) != frozen['training_sha256']):
        raise ValueError('Source or training provenance changed')
    profiles = candidates(json.loads((source / (contract['prior_selection'] + '.json')).read_text())['offline_candidate'])
    if set(rows) != set(profiles):
        raise ValueError('Training candidate set changed')
    for name, profile in profiles.items():
        if (fit.cal.sha256(output / (name + '.json')) != contract['profile_hashes'][name]
                or read(name + '.json') != {'offline_candidate': profile}):
            raise ValueError('Candidate profile changed')
    validate_windows(rows, fit.cal.TRAINING)
    scores = {k: score(v) for k, v in rows.items()}
    if frozen['scores'] != scores or choose(scores) != frozen['selected']:
        raise ValueError('Training choice changed')
    return frozen['selected']


def summarize(records, root):
    output = {}
    for name, rows in records.items():
        yaw, depth, rates = [], [], []
        for row in rows:
            folder = root / name / row['trial'] / str(row['index'])
            attitude = np.loadtxt(folder / 'attitude.csv', delimiter=',', skiprows=1, ndmin=2)
            pressure = np.loadtxt(folder / 'pressure.csv', delimiter=',', skiprows=1, ndmin=2)
            angular = np.loadtxt(folder / 'rates.csv', delimiter=',', skiprows=1, ndmin=2)
            yaw.extend(attitude[:, 3])
            depth.extend((pressure[:, 1] - pressure[0, 1]) / (fit.cal.replay.RHO * fit.cal.replay.G))
            rates.extend(angular[:, 3])
        output[name] = {key: dict(n=len(v), rmse=float(np.sqrt(np.mean(np.square(v)))),
                                  bias=float(np.mean(v)), abs_p95=float(np.percentile(np.abs(v), 95)))
                        for key, v in [('yaw_rad', yaw), ('depth_m', depth), ('yaw_rate_rad_s', rates)]}
    return output



def export_report(output, result):
    """Export per-horizon errors and signed yaw residuals for every evaluation window."""
    from tools.ut27_results import table

    root = output / 'evaluation'
    selected = result['selected']
    by_name = {}
    rows = []
    for name, records in result['evaluation_windows'].items():
        traces = list(refit_report._traces(root / name, records))
        by_name[name] = traces
        rows.extend(refit_report._table(name, traces))
    table(output, 'motion', rows)
    residuals = [dict(candidate=name, trial=trial, window=index, time_s=float(t), yaw_error_rad=float(error))
                 for name, traces in by_name.items() for trial, index, signals in traces
                 for t, error in zip(*signals['yaw_rad'], strict=True)]
    table(output, 'yaw-residuals', residuals)
    lookup = {(r['model'], r['horizon_s']): r['rmse'] for r in rows
              if r['trial'] == 'pooled' and r['observable'] == 'yaw_rad'}
    hi = max(lookup.values()) * 1.1 or 1.
    svg = refit_report._svg('Frozen yaw profile evaluation on reused DFKI recordings', 1100, 520)
    text, line = refit_report._text, refit_report._line
    svg += [text(40, 40, 'Yaw error on four previously analyzed recordings', 24, weight=700),
            text(40, 67, '12 paired 10 s windows · Newton CPU at 1 ms · Training-selected profile', 14),
            text(40, 105, 'A   Wrapped yaw RMSE (rad)', 17, weight=700),
            text(590, 105, 'B   Selected yaw residual by window (rad)', 17, weight=700)]
    names = list(by_name)
    colors = ('#8293a7', '#007e78')
    for i, name in enumerate(names):
        svg += [line(43 + i*180, 137, 60 + i*180, 137, colors[i], 7),
                text(69 + i*180, 141, name, 12)]
    for i in range(5):
        y = 415 - 55*i
        svg += [line(90, y, 520, y), text(80, y+4, f'{hi*i/4:.2f}', 12, anchor='end')]
    for i, h in enumerate(HORIZONS):
        x = 150 + i*100
        for j, name in enumerate(names):
            height = 220 * lookup[name, h] / hi
            svg.append(f'<rect x="{x-20+j*25}" y="{415-height:.2f}" width="20" height="{height:.2f}" fill="{colors[j]}"/>')
        svg.append(text(x, 439, f'{h} s', 13, anchor='middle'))
    samples = [signals['yaw_rad'] for _, _, signals in by_name[selected]]
    t = samples[0][0]
    if any(not np.array_equal(a[0], t) for a in samples):
        raise ValueError('Inconsistent attitude timestamps')
    values = np.array([a[1] for a in samples])
    bound = max(0.1, math.ceil(np.max(np.abs(values))*5)/5)
    for value in np.linspace(-bound, bound, 5):
        y = 292 - value * 112 / bound
        svg += [line(630, y, 1060, y), text(620, y+4, f'{value:.1f}', 12, anchor='end')]
    for i, values_one in enumerate([*values, values.mean(axis=0)]):
        coords = ' '.join(f'{630+43*x:.2f},{292-v*112/bound:.2f}' for x,v in zip(t, values_one, strict=True))
        color, width = ('#142e49', 2.5) if i == len(values) else ('#80b6b2', 1.2)
        svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="{width}"/>')
    for i in range(0, 11, 2):
        svg.append(text(630+i*43, 439, f'{i} s', 12, anchor='middle'))
    svg += [line(40, 466, 1060, 466), text(40, 494, 'Wrapped residual = simulated yaw minus measured yaw. Dark line shows mean.', 13)]
    (output / 'yaw.svg').write_text('\n'.join(svg + ['</svg>\n']))


def run(bags, source, output, workers):
    if not 1 <= workers <= 6:
        raise ValueError('Choose 1 to 6 workers')
    bags, source, output = (p.resolve() for p in (bags, source, output))
    if output.is_relative_to(bags) or output.is_relative_to(source):
        raise ValueError('Output must be outside input directories')
    fit.setup_environment()
    prior = fit.check_freeze(bags, source)
    profiles = candidates(json.loads((source / (prior + '.json')).read_text())['offline_candidate'])
    output.mkdir(parents=True, exist_ok=False)
    for name, profile in profiles.items():
        fit.save(output / (name + '.json'), {'offline_candidate': profile})
    contract = dict(prior_selection=prior, sources=fit.provenance(bags), training=list(fit.cal.TRAINING),
                    evaluation=list(fit.cal.EVALUATION), regression_independent=False,
                    profile_hashes={k: fit.cal.sha256(output / (k + '.json')) for k in profiles},
                    selection='minimum equally weighted yaw and yaw-rate error across four horizons',
                    depth_limit='each training horizon at most 105% of baseline', deployed=False)
    fit.save(output / 'contract.json', contract)
    records = windows(bags, output / 'training', profiles, fit.cal.TRAINING, workers)
    scores = {k: score(v) for k, v in records.items()}
    selected = choose(scores)
    fit.save(output / 'training.json', records)
    fit.save(output / 'freeze.json', dict(selected=selected, scores=scores, contract_sha256=fit.digest(contract),
                                         training_sha256=fit.digest(records)))
    print('Frozen training selection', selected, flush=True)
    check_freeze(bags, source, output)
    names = list(dict.fromkeys(('baseline', selected)))
    evaluation = windows(bags, output / 'evaluation', names, fit.cal.EVALUATION, workers)
    check_freeze(bags, source, output)
    result = dict(selected=selected, training=scores, evaluation=summarize(evaluation, output / 'evaluation'),
                  evaluation_windows=evaluation, regression_independent=False, deployed=False,
                  freeze_sha256=fit.cal.sha256(output / 'freeze.json'))
    export_report(output, result)
    with (output / 'summary.csv').open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['candidate', 'axis', 'n', 'rmse', 'bias', 'abs_p95'])
        writer.writeheader()
        for name, axes in result['evaluation'].items():
            for axis, values in axes.items():
                writer.writerow(dict(candidate=name, axis=axis, **values))
    fit.save(output / 'result.json', result)
    return result



def _long_task(args):
    """Replay 30 s of a frozen profile in an isolated worker process."""
    from unittest.mock import patch

    bags, output, name, trial, *target = args
    destination = output / (target[0] if target else 'long-30s')
    fit.setup_environment()
    streams = fit.streams_for(bags / trial)
    start = max(a[0, 0] for a in streams.values())
    end = min(a[-1, 0] for a in streams.values())
    if end - start < 30.25:
        raise ValueError('Trial cannot cover the 30 s replay')
    folder = destination / name / trial
    folder.parent.mkdir(parents=True, exist_ok=True)
    log = destination / f'{name}-{trial}.log'
    poses = []
    with log.open('x') as stream, redirect_stdout(stream), patch.object(fit.cal.replay, 'DURATION', 30.):
        row = fit.cal.run_window(streams, start, folder, output / f'{name}.json', 'newton-mujoco',
                                 velocity_body=fit.heave_velocity(streams, start), pose_samples=poses)
    angles = fit.attitude_errors(poses, streams['attitude'], start)
    if angles[-1, 0] < 29.99:
        raise ValueError('Incomplete 30 second attitude trace')
    np.savetxt(folder / 'attitude.csv', angles, delimiter=',', comments='',
               header='t_s,roll_rad,pitch_rad,yaw_rad,geodesic_rad')
    row.pop('step_cost_ms', None)
    row.update(trial=trial, index=0, attitude_rad=fit.cal.replay._summary(angles[:, 1:]))
    return name, row


def long_check(bags, source, output, workers):
    """Replay the frozen profiles for 30 s from each evaluation recording start."""
    if not 1 <= workers <= 6:
        raise ValueError('Choose 1 to 6 workers')
    bags, source, output = (p.resolve() for p in (bags, source, output))
    selected = check_freeze(bags, source, output)
    names = list(dict.fromkeys(('baseline', selected)))
    destination = output / 'long-30s'
    destination.mkdir(exist_ok=False)
    tasks = [(bags, output, name, trial) for name in names for trial in fit.cal.EVALUATION]
    records = {name: [] for name in names}
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        for name, row in pool.map(_long_task, tasks):
            records[name].append(row)
            print('long-30s', name, row['trial'], flush=True)
    for name, rows in records.items():
        if len(rows) != len(fit.cal.EVALUATION) or {r['trial'] for r in rows} != set(fit.cal.EVALUATION):
            raise ValueError(f'Incomplete 30 s trials for {name}')
    if len(names) == 2:
        a = {(r['trial'], r['start_s']) for r in records[names[0]]}
        b = {(r['trial'], r['start_s']) for r in records[names[1]]}
        if a != b:
            raise ValueError('30 s replay starts do not match')
    check_freeze(bags, source, output)
    result = dict(selected=selected, duration_s=30., starts='common channel start',
                  freeze_sha256=fit.cal.sha256(output / 'freeze.json'), regression_independent=False,
                  deployed=False, requires_review=any(r['contact_steps'] for rows in records.values() for r in rows),
                  windows=records, metrics=summarize_long(records, destination))
    fit.save(destination / 'result.json', result)
    return result


def summarize_long(records, destination):
    result = {}
    for name, rows in records.items():
        values = {'yaw_rad': [], 'depth_m': [], 'yaw_rate_rad_s': []}
        for row in rows:
            folder = destination / name / row['trial']
            attitude = np.loadtxt(folder / 'attitude.csv', delimiter=',', skiprows=1, ndmin=2)
            pressure = np.loadtxt(folder / 'pressure.csv', delimiter=',', skiprows=1, ndmin=2)
            angular = np.loadtxt(folder / 'rates.csv', delimiter=',', skiprows=1, ndmin=2)
            values['yaw_rad'].extend(attitude[:, 3])
            values['depth_m'].extend((pressure[:, 1] - pressure[0, 1]) / (fit.cal.replay.RHO * fit.cal.replay.G))
            values['yaw_rate_rad_s'].extend(angular[:, 3])
        result[name] = {key: dict(n=len(v), rmse=float(np.sqrt(np.mean(np.square(v)))),
                                  bias=float(np.mean(v)), abs_p95=float(np.percentile(np.abs(v), 95)))
                        for key, v in values.items()}
    return result



def choose_joint(short, long):
    """Require both training yaw RMSEs to improve, plus bounded depth and contacts."""
    if set(short) != set(long) or 'baseline' not in short:
        raise ValueError('Joint training candidate set mismatch')
    base_short, base_long = short['baseline'], long['baseline']
    feasible = []
    for name in short:
        a, b = short[name], long[name]
        if (not a['contacts'] and b['contact_steps'] == 0
                and all(a['horizons'][str(h)]['depth_m'] <= base_short['horizons'][str(h)]['depth_m'] * 1.05 + 1e-12
                        for h in HORIZONS)
                and b['depth_m']['rmse'] <= base_long['depth_m']['rmse'] * 1.05 + 1e-12
                and (name == 'baseline' or (a['horizons']['10']['yaw_rad'] < base_short['horizons']['10']['yaw_rad']
                                           and b['yaw_rad']['rmse'] < base_long['yaw_rad']['rmse']))):
            feasible.append(name)
    if 'baseline' not in feasible:
        raise ValueError('Baseline joint training is not feasible')
    def objective(name):
        a, b = short[name], long[name]
        return (a['objective'] + (b['yaw_rad']['rmse'] ** 2 + (b['yaw_rate_rad_s']['rmse'] / .2) ** 2) / 2) / 2
    if any(not math.isfinite(objective(k)) for k in feasible):
        raise ValueError('Invalid joint objective')
    return min(feasible, key=lambda k: (objective(k), k != 'baseline', k))


def _long_split(bags, output, names, trials, workers, destination):
    root = output / destination
    root.mkdir(parents=True, exist_ok=False)
    tasks = [(bags, output, name, trial, destination) for name in names for trial in trials]
    records = {name: [] for name in names}
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        for name, row in pool.map(_long_task, tasks):
            records[name].append(row)
            print(destination, name, row['trial'], flush=True)
    reference = None
    for rows in records.values():
        identities = {(r['trial'], r['start_s']) for r in rows}
        if len(rows) != len(trials) or {t for t, _ in identities} != set(trials):
            raise ValueError('Incomplete long trial set')
        if reference is None:
            reference = identities
        elif identities != reference:
            raise ValueError('Long replay starts do not match')
    metrics = summarize_long(records, root)
    for name, rows in records.items():
        metrics[name]['contact_steps'] = sum(r['contact_steps'] for r in rows)
    return records, metrics


def joint_check(bags, source, output, workers):
    """Select on 10 and 30 s training, freeze, then evaluate the same recordings."""
    if not 1 <= workers <= 6:
        raise ValueError('Choose 1 to 6 workers')
    bags, source, output = (p.resolve() for p in (bags, source, output))
    check_freeze(bags, source, output)
    prior = json.loads((output / 'freeze.json').read_text())
    short = prior['scores']
    names = list(short)
    train, metrics = _long_split(bags, output, names, fit.cal.TRAINING, workers, 'joint-30s/training')
    check_freeze(bags, source, output)
    selected = choose_joint(short, metrics)
    fingerprint = fit.cal.sha256(output / 'freeze.json')
    frozen = dict(selected=selected, prior_freeze_sha256=fingerprint, training=metrics,
                  training_windows=train, selection='minimum joint short/long objective with both yaw RMSEs improved',
                  depth_limit='each short horizon and 30 s training depth at most 105% of baseline',
                  regression_independent=False, deployed=False)
    fit.save(output / 'joint-30s/freeze.json', frozen)
    print('Frozen joint selection', selected, flush=True)
    # Re-read and verify the frozen training data before touching evaluation streams.
    reread = json.loads((output / 'joint-30s/freeze.json').read_text())
    rechecked = summarize_long(train, output / 'joint-30s/training')
    for name, rows in train.items():
        rechecked[name]['contact_steps'] = sum(r['contact_steps'] for r in rows)
    if (reread != frozen or reread['training'] != rechecked or fit.cal.sha256(output / 'freeze.json') != fingerprint
            or check_freeze(bags, source, output) != prior['selected']
            or choose_joint(short, reread['training']) != selected):
        raise ValueError('Joint training freeze changed')
    eval_names = list(dict.fromkeys(('baseline', selected)))
    evaluation, eval_metrics = _long_split(bags, output, eval_names, fit.cal.EVALUATION, workers,
                                            'joint-30s/evaluation')
    short_records = windows(bags, output / 'joint-evaluation-10s', eval_names, fit.cal.EVALUATION, workers)
    short_metrics = summarize(short_records, output / 'joint-evaluation-10s')
    check_freeze(bags, source, output)
    result = dict(selected=selected, freeze_sha256=fit.cal.sha256(output / 'joint-30s/freeze.json'),
                  duration_s=30., regression_independent=False, deployed=False,
                  evaluation_windows=evaluation, evaluation=eval_metrics,
                  evaluation_10s_windows=short_records, evaluation_10s=short_metrics,
                  requires_review=any(v['contact_steps'] for v in eval_metrics.values()))
    fit.save(output / 'joint-30s/result.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path)
    parser.add_argument('source', type=Path, help='Previous frozen heave fit directory')
    parser.add_argument('output', type=Path)
    parser.add_argument('--workers', type=int, default=4)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--long-check', action='store_true', help='Replay frozen profiles for 30 seconds')
    modes.add_argument('--joint-check', action='store_true', help='Freeze a joint 10/30 s training choice and evaluate')
    opts = parser.parse_args()
    try:
        if opts.joint_check:
            result = joint_check(opts.bags, opts.source, opts.output, opts.workers)
            print(json.dumps(dict(selected=result['selected'], evaluation=result['evaluation']), indent=2))
        elif opts.long_check:
            result = long_check(opts.bags, opts.source, opts.output, opts.workers)
            print(json.dumps(dict(selected=result['selected'], evaluation=result['metrics']), indent=2))
        else:
            result = run(opts.bags, opts.source, opts.output, opts.workers)
            print(json.dumps(dict(selected=result['selected'], evaluation=result['evaluation']), indent=2))
    except (OSError, KeyError, ValueError, RuntimeError) as exc:
        parser.exit(1, f'Yaw refit: {exc}\n')


if __name__ == '__main__':
    main()
