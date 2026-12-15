#!/usr/bin/env python3
"""Repeat the existing isolated BlueROV2 physics trial and compare like conditions."""
from __future__ import annotations

import argparse
import hashlib
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import statistics
import subprocess
import sys
import threading
import uuid

ROOT = Path(__file__).resolve().parents[2]
STORE = Path(os.environ.get("UUV_EVIDENCE_DIR", ROOT / ".agent-local" / "benchmarks"))
KEYS = ('scope', 'engine', 'scenario', 'profile', 'n', 'dt_s', 'warmup_s', 'device',
        'cuda_graph', 'gpu_name', 'versions', 'input_sha256', 'profile_sha256', 'scene_sha256',
        'initial_pose', 'initial_twist', 'actuator_order', 'wiring', 'added_mass_diag',
        'root_mass_kg', 'root_com_m', 'root_inertia_kg_m2')


def atomic_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(f'.{path.name}.{uuid.uuid4().hex}.tmp')
    try:
        temp.write_text(json.dumps(payload, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def environment():
    cpu = 'unknown'
    try:
        for line in Path('/proc/cpuinfo').read_text().splitlines():
            if line.startswith('model name'):
                cpu = line.split(':', 1)[1].strip()
                break
    except OSError:
        pass
    return {'system': platform.system(), 'machine': platform.machine(), 'cpu': cpu,
            'python': platform.python_version(), 'kernel': platform.release()}


def runtime_configuration():
    """Record settings that can affect solver threading and CUDA device selection."""
    keys = ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'CUDA_VISIBLE_DEVICES')
    result = {}
    for key in keys:
        value = os.environ.get(key)
        # These settings are IDs or integers, never arbitrary environment contents.
        if value is not None and len(value) <= 128 and all(c.isalnum() or c in ',._-' for c in value):
            result[key] = value
    return result


class GpuSampler:
    """Sample device-wide NVIDIA utilization and allocated VRAM once per second."""

    def __init__(self, enabled):
        self.enabled = enabled
        self.samples = []
        self.error = None
        self.stop_event = threading.Event()
        self.thread = None

    def sample(self):
        command = ['nvidia-smi', '--query-gpu=uuid,name,utilization.gpu,memory.used',
                   '--format=csv,noheader,nounits']
        completed = subprocess.run(command, capture_output=True, text=True, timeout=2, check=True)
        for line in completed.stdout.splitlines():
            columns = [value.strip() for value in line.split(',')]
            if len(columns) != 4:
                raise ValueError('Unexpected nvidia-smi output')
            self.samples.append({'time_utc': datetime.now(timezone.utc).isoformat(),
                                 'uuid': columns[0], 'name': columns[1],
                                 'utilization_pct': float(columns[2]), 'vram_used_mib': float(columns[3])})

    def loop(self):
        while not self.stop_event.is_set():
            try:
                self.sample()
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                self.error = type(exc).__name__
                return
            self.stop_event.wait(1.)

    def start(self):
        if self.enabled:
            self.thread = threading.Thread(target=self.loop, daemon=True)
            self.thread.start()

    def finish(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=3.)
        return {'scope': 'device-wide, including other processes, one-second polling',
                'samples': self.samples, 'error': self.error,
                'status': 'sampled' if self.samples else ('unavailable' if self.enabled else 'not requested')}


def conditions(metrics, host):
    """Build a comparison contract, independent of source revision and timing."""
    return {'host': host, 'trial': {key: metrics.get(key) for key in KEYS}}


def gate(current, baseline, max_ratio=1.10):
    """Score a heuristic P99 regression and separately report the 0.5 ms target."""
    if current <= 0 or baseline <= 0:
        raise ValueError('P99 must be positive')
    return {'p99_change_pct': 100 * (current / baseline - 1),
            'max_ratio': max_ratio, 'performance_pass': current <= max_ratio * baseline,
            'goal_0_5ms_pass': current <= .5}


def write_svg(path, values):
    width, height = 620, 260
    vmax = max([.5, *values]) * 1.25
    bars = []
    for i, value in enumerate(values):
        x = 80 + i * min(120, 430 / max(1, len(values)))
        h = value / vmax * 160
        bars.append(f'<rect x="{x:.1f}" y="{205-h:.1f}" width="48" height="{h:.1f}" fill="#007f80"/>'
                    f'<text x="{x+24:.1f}" y="{198-h:.1f}" text-anchor="middle">{value:.3f}</text>'
                    f'<text x="{x+24:.1f}" y="225" text-anchor="middle">{i+1}</text>')
    goal = 205 - .5 / vmax * 160
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">'
           '<rect width="100%" height="100%" fill="white"/><g font-family="sans-serif" font-size="13" fill="#243e58">'
           '<text x="30" y="25" font-size="17">Physics-only P99 by repeat (ms)</text>'
           f'<line x1="50" y1="{goal:.1f}" x2="585" y2="{goal:.1f}" stroke="#cb531c" stroke-dasharray="5 4"/>'
           f'<text x="535" y="{goal-6:.1f}">0.5 ms</text>{"".join(bars)}'
           '<text x="30" y="250">No sensor, FCU, wall pacing or rendering</text></g></svg>')
    path.write_text(svg, encoding='utf-8')


def read_metrics(folder):
    metrics = json.loads((folder / 'metrics.json').read_text(encoding='utf-8'))
    from tools.vehicle_trial import digest
    if metrics['trace_sha256'] != digest(folder / 'trace.npz'):
        raise ValueError(f'Trace checksum mismatch in {folder.name}')
    return metrics


def compare_trace(first, second, scenario):
    import numpy as np
    from tools.vehicle_trial import errors
    with np.load(first / 'trace.npz', allow_pickle=False) as a, np.load(second / 'trace.npz', allow_pickle=False) as b:
        if not np.array_equal(a['pwm'], b['pwm']):
            raise ValueError('PWM inputs differ')
        result = errors(a['state'], b['state'])
        contacts = bool(np.any(a['state'][:, 14]) or np.any(b['state'][:, 14]))
        count = len(a['state'])
    limits = json.loads((ROOT / 'docx/validation/ut27-data/numeric-gates.json').read_text())['smooth_open_water']
    eligible = scenario in ('rest', 'decay', 'cycle') and not contacts
    limits = limits['absolute_rmse_60_s' if count >= 120000 else 'absolute_rmse_1_to_10_s']
    return {'errors': result, 'gate': limits if eligible else None,
            'passes': all(result[k] <= v for k, v in limits.items()) if eligible else None,
            'reason': None if eligible else 'No established numeric gate for contacts or this scenario'}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--profile', action='store_true', help='Run cProfile; exclude its timing from benchmark comparisons')
    args = cli.parse_args()
    device = os.environ.get('DEVICE', 'cpu')
    scenario = os.environ.get('SCENARIO', 'partial')
    repeats = int(os.environ.get('REPEATS', '2'))
    seconds = int(os.environ.get('AGENT_SECONDS', '1'))
    if device not in ('cpu', 'cuda') or scenario not in ('rest', 'decay', 'cycle', 'partial', 'entry', 'floor'):
        raise ValueError('DEVICE must be cpu or cuda and SCENARIO must be a supported vehicle trial')
    if not 1 <= repeats <= 20 or not 1 <= seconds <= 600:
        raise ValueError('REPEATS must be 1 to 20 and AGENT_SECONDS must be 1 to 600')
    if args.profile:
        repeats = 1
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    dest = STORE / f'{stamp}-{uuid.uuid4().hex[:8]}'
    dest.mkdir(parents=True, exist_ok=False)
    python = sys.executable
    host = environment()
    host['runtime'] = runtime_configuration()
    host['gpu_sampling'] = 'nvidia-smi device-wide at 1 Hz' if device == 'cuda' else 'disabled'
    commands, measurements = [], []
    result = {'created_utc': stamp, 'mode': 'profile' if args.profile else 'benchmark',
              'scope': 'unpaced physics only', 'host': host, 'repeats': repeats,
              'seconds': seconds, 'profile': 'bluerov2_cad', 'scenario': scenario, 'device': device,
              'warmup_s': .1, 'result_directory': str(dest), 'status': 'running',
              'not_measured': ['deadline misses', 'live sensors and controller']}
    try:
        result['revision'] = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
        result['branch'] = subprocess.check_output(['git', 'branch', '--show-current'], cwd=ROOT, text=True).strip()
        result['working_tree'] = subprocess.check_output(['git', 'status', '--short'], cwd=ROOT, text=True).splitlines()
        for i in range(repeats):
            run = dest / f'run-{i+1}'
            prefix = [python, '-m', 'cProfile', '-o', str(dest / 'profile.pstats')] if args.profile else [python]
            command = [*prefix, '-m', 'tools.vehicle_trial', 'run', str(run), '--engine', 'newton-mujoco',
                       '--profile', 'bluerov2_cad', '--scenario', scenario, '--seconds', str(seconds),
                       '--warmup', '.1', '--device', device]
            commands.append(command)
            sampler = GpuSampler(device == 'cuda')
            sampler.start()
            try:
                with (dest / f'run-{i+1}.log').open('w', encoding='utf-8') as log:
                    subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True,
                                   timeout=max(180, seconds * 20))
            finally:
                result.setdefault('gpu_sampling', []).append(sampler.finish())
            measurements.append(read_metrics(run))
        contract = conditions(measurements[0], host)
        if any(conditions(row, host) != contract for row in measurements):
            raise ValueError('Repeated runs have different conditions')
        result.update(commands=commands, conditions=contract,
                      p99_ms=[m['measured']['p99_ms'] for m in measurements],
                      p50_ms=[m['measured']['p50_ms'] for m in measurements],
                      over_budget_pct=[m['measured']['over_budget_pct'] for m in measurements],
                      compute_steps_s=[m['measured']['compute_steps_s'] for m in measurements],
                      cpu_pct=[m['cpu_pct'] for m in measurements],
                      peak_process_rss_mib=[m['peak_process_rss_mib'] for m in measurements],
                      original_results=[f'run-{i+1}' for i in range(repeats)])
        result['p99_median_ms'] = statistics.median(result['p99_ms'])
        result['goal_0_5ms_pass'] = None if args.profile else result['p99_median_ms'] <= .5
        result['comparison'] = {'status': 'profile overhead invalidates timing comparison'} if args.profile else {'status': 'no baseline'}
        baseline = os.environ.get('BASELINE')
        identity = hashlib.sha256(json.dumps([contract, repeats], sort_keys=True).encode()).hexdigest()
        pointer = STORE / "baselines" / (identity + ".json")
        pointer.parent.mkdir(exist_ok=True)
        if not args.profile and not baseline and pointer.exists():
            baseline = json.loads(pointer.read_text())['directory']
        if not args.profile and baseline:
            source = Path(baseline).expanduser().resolve(strict=True)
            previous = json.loads((source / 'summary.json').read_text())
            if previous.get('mode') != 'benchmark' or previous.get('status') != 'passed':
                raise ValueError('Baseline must be a completed, passing unpaced benchmark')
            if previous['conditions'] != contract or previous['repeats'] != repeats:
                result['comparison'] = {'status': 'incomparable', 'reason': 'Hardware, software, inputs, profile, scene, repeat count or timing conditions differ', 'baseline': str(source)}
            else:
                # Verify both trace hashes before computing actual state residuals.
                prior_metrics = read_metrics(source / 'run-1')
                if conditions(prior_metrics, host) != contract:
                    raise ValueError('Baseline trial differs from its saved conditions')
                numeric = compare_trace(source / 'run-1', dest / 'run-1', scenario)
                timing = gate(result['p99_median_ms'], previous['p99_median_ms'])
                result['comparison'] = {'status': 'compared', 'baseline': str(source), 'numeric': numeric, 'timing': timing}
        comparison = result['comparison']
        result['status'] = 'incomparable' if comparison.get('status') == 'incomparable' else 'passed'
        if comparison.get('status') == 'compared' and (not comparison['timing']['performance_pass'] or comparison['numeric']['passes'] is False):
            result['status'] = 'regression'
        numeric = comparison.get('numeric', {})
        result['accuracy'] = ('passed' if numeric.get('passes') is True else
                              'failed' if numeric.get('passes') is False else 'unverified')
        write_svg(dest / 'timing.svg', result['p99_ms'])
        rows = ['# Physics-only benchmark', '', '| Repeat | P50 (ms) | P99 (ms) | Over budget (%) | Steps/s |', '| --- | ---: | ---: | ---: | ---: |']
        for i, values in enumerate(zip(result['p50_ms'], result['p99_ms'], result['over_budget_pct'], result['compute_steps_s']), 1):
            rows.append(f'| {i} | ' + ' | '.join(f'{v:.4f}' for v in values) + ' |')
        rows.extend(['', f"Status: {result['status']}", f"Comparison: {comparison['status']}", f"Numerical gate: {result['accuracy']}",
                     'P99 0.5 ms goal: ' + ('not assessed with profiling' if args.profile else ('pass' if result['goal_0_5ms_pass'] else 'miss')),
                     'The 10% regression bound is a screening threshold, not a physical accuracy claim.',
                     'Scope excludes sensors, controller, transport, pacing and rendering.'])
        if comparison.get('status') == 'compared':
            rows.extend(['', '## Baseline comparison', '',
                         f"P99 change: {comparison['timing']['p99_change_pct']:+.2f}%",
                         f"Performance screen: {comparison['timing']['performance_pass']}",
                         f"Numeric result: {comparison['numeric']['passes']}",
                         '| Metric | Difference |', '| --- | ---: |'])
            rows.extend(f'| {key} | {value:.8g} |' for key, value in comparison['numeric']['errors'].items())
        (dest / 'report.md').write_text('\n'.join(rows) + '\n', encoding='utf-8')
        atomic_json(dest / 'summary.json', result)
        if not args.profile and not baseline and result['status'] == 'passed':
            # Exclusive creation retains the first baseline across repeat invocations.
            try:
                with pointer.open('x', encoding='utf-8') as f:
                    json.dump({'directory': str(dest)}, f)
                    f.write('\n')
            except FileExistsError:
                pass
        atomic_json(STORE / 'latest.json', result)
        print(f"{result['status']}: {dest} (physics-only median P99 {result['p99_median_ms']:.4f} ms, {comparison['status']}, numerical gate {result['accuracy']})")
        return 1 if result['status'] == 'regression' else (2 if comparison.get('status') == 'incomparable' else 0)
    except (ValueError, OSError, KeyError, subprocess.SubprocessError) as exc:
        result.update(status='failed', error=str(exc), commands=commands)
        atomic_json(dest / 'summary.json', result)
        atomic_json(STORE / 'latest.json', result)
        print(f'Benchmark failed: {exc}. See {dest}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))
    raise SystemExit(main())
