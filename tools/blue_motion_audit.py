"""Compare frozen BlueROV2 replays with DFKI motion-capture records.

The marker alignment is fixed at the first recorded replay sample. The physical
tracking origin relative to base_link is unknown, so relative-position and
velocity differences remain proxies that include unknown lever-arm effects.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
import multiprocessing
from importlib.metadata import version
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from tools import blue_horizon_fit as horizon
from tools import blue_initial_fit as blue

TRIALS = ("random", "circle", "5m", "10m", "15m", "7m", "12m", "14m", "serpentine")
MARKERS = [f"rov_{name}_{axis}" for name in ("front_left", "front_right", "back_right") for axis in "xyz"]
G = 9.80665


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def marker_axes(values):
    """Return marker-derived FLU rotation in the mocap world, rejecting degeneracy."""
    p = np.asarray(values, dtype=float)
    if p.shape != (9,) or not np.isfinite(p).all():
        return None
    left, front, rear = p.reshape(3, 3)
    forward = front - rear
    n = np.linalg.norm(forward)
    if n < 1.e-6:
        return None
    forward /= n
    right = front - left
    right -= right.dot(forward) * forward
    n = np.linalg.norm(right)
    if n < 1.e-6:
        return None
    right /= n
    down = np.cross(forward, right)
    return np.column_stack((forward, -right, -down))


def metrics(values):
    a = np.asarray(values, dtype=float)
    if a.ndim != 2 or a.shape[1] != 3 or not len(a) or not np.isfinite(a).all():
        raise ValueError("Expected nonempty finite XYZ residuals")
    return dict(n=len(a), rmse=np.sqrt(np.mean(a * a, axis=0)).tolist(),
                bias=np.mean(a, axis=0).tolist(), abs_p95=np.percentile(abs(a), 95, axis=0).tolist())


def mocap_reference(raw, source_times):
    """Sample independent mocap streams with no interpolation over gaps."""
    from uuv_mujoco.real2sim.prepare_dfki_bluerov2 import read_csv, interpolate
    t = np.asarray(source_times, dtype=float)
    positions, pos_valid = interpolate(read_csv(raw / "pose.csv"),
                                       [f"pos_{a}" for a in "xyz"], t, .04)
    velocities, vel_valid = interpolate(read_csv(raw / "velocity.csv"),
                                       [f"linear_{a}" for a in "xyz"], t, .04)
    markers, marker_valid = interpolate(read_csv(raw / "qtm_rov.csv"), MARKERS, t, .04001)
    axes = [marker_axes(row) if valid else None for row, valid in zip(markers, marker_valid)]
    marker_valid = np.array([r is not None for r in axes], dtype=bool)
    return positions, velocities, axes, pos_valid, vel_valid, marker_valid


def dropped_intervals(times, valid):
    """Describe consecutive invalid 100 Hz samples in seconds after release."""
    bad = ~np.asarray(valid, dtype=bool)
    edges = np.diff(np.r_[False, bad, False].astype(int))
    starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    return [[float(times[a]), float(times[b-1])] for a, b in zip(starts, ends)]


def compare_states(states, ref):
    """Compare paired traces using a single initial marker-frame alignment."""
    a, b = (np.asarray(x, dtype=float) for x in states)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 11 or len(a) < 2:
        raise ValueError("Expected paired time, position, quaternion and velocity traces")
    if not (np.isfinite(a).all() and np.isfinite(b).all() and np.allclose(a[:, 0], b[:, 0], atol=1e-9, rtol=0)
            and np.all(np.diff(a[:, 0]) > 0.)):
        raise ValueError("Invalid paired simulation traces")
    pos, vel, axes, pmask, vmask, mmask = ref
    if any(len(x) != len(a) for x in ref):
        raise ValueError("Unpaired reference")
    # Use the first sample alone to fix pose and rotation. A later marker or
    # pose cannot retroactively define the initial transform.
    valid = bool(pmask[0] and mmask[0])
    result = dict(samples=len(a), position_valid=int(np.sum(pmask)),
                  velocity_valid=int(np.sum(vmask)), marker_valid=int(np.sum(mmask)),
                  initial_alignment_available=valid, position=None, velocity=None, body_velocity=None,
                  position_dropped_intervals_s=dropped_intervals(a[:, 0], pmask),
                  velocity_dropped_intervals_s=dropped_intervals(a[:, 0], vmask))
    residuals = np.full((len(a), 18), np.nan)
    # Each measured sample and each simulation uses its own instantaneous
    # body orientation. This comparison does not need world-frame alignment.
    # Both models use the same validity mask for unbiased pairing.
    norms = [np.linalg.norm(state[:, 4:8], axis=1) for state in (a, b)]
    body_mask = vmask & mmask & np.isfinite(vel).all(axis=1)
    for norm in norms:
        body_mask &= np.isfinite(norm) & (np.abs(norm - 1.) <= 1.e-5)
    result['body_velocity_valid'] = int(np.sum(body_mask))
    result['body_velocity_dropped_intervals_s'] = dropped_intervals(a[:, 0], body_mask)
    if body_mask.any():
        indices = np.flatnonzero(body_mask)
        reference_body = np.array([axes[i].T @ vel[i] for i in indices])
        for i, state in enumerate((a, b)):
            rotation = Rotation.from_quat(state[indices][:, [5, 6, 7, 4]])
            modeled_body = rotation.inv().apply(state[indices, 8:11])
            residuals[indices, 12+i*3:15+i*3] = modeled_body - reference_body
        result['body_velocity'] = {
            k: metrics(residuals[indices, 12+i*3:15+i*3])
            for i, k in enumerate(('baseline', 'candidate'))
        }
    if not valid:
        result['reason'] = 'Pose or nondegenerate marker axes unavailable at the first replay sample'
        return result, residuals
    rot = Rotation.from_quat(a[0, [5, 6, 7, 4]]).as_matrix()
    transform = rot @ axes[0].T
    # Both starts must be identical. It prevents model-specific trajectory fitting.
    if not np.allclose(a[0, 1:8], b[0, 1:8], atol=1e-9, rtol=0):
        raise ValueError("Different initial poses")
    ref_pos = (pos - pos[0]) @ transform.T
    ref_vel = vel @ transform.T
    position_mask = pmask & np.isfinite(ref_pos).all(axis=1)
    velocity_mask = vmask & np.isfinite(ref_vel).all(axis=1)
    for i, state in enumerate((a, b)):
        residuals[position_mask, i*3:i*3+3] = state[position_mask, 1:4] - state[0, 1:4] - ref_pos[position_mask]
        residuals[velocity_mask, 6+i*3:9+i*3] = state[velocity_mask, 8:11] - ref_vel[velocity_mask]
    result['position'] = {k: metrics(residuals[position_mask, i*3:i*3+3])
                          for i, k in enumerate(('baseline', 'candidate'))} if position_mask.any() else None
    result['velocity'] = {k: metrics(residuals[velocity_mask, 6+i*3:9+i*3])
                          for i, k in enumerate(('baseline', 'candidate'))} if velocity_mask.any() else None
    return result, residuals


def svg_path(x, y, stride=4):
    """Build SVG path segments without joining across invalid samples."""
    x, y = np.asarray(x), np.asarray(y)
    if x.shape != y.shape or x.ndim != 1 or stride < 1:
        raise ValueError('Expected matched one-dimensional coordinates')
    valid = np.isfinite(x) & np.isfinite(y)
    edges = np.diff(np.r_[False, valid, False].astype(int))
    starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    commands = []
    for start, end in zip(starts, ends):
        indices = list(range(start, end, stride))
        if indices[-1] != end - 1:
            indices.append(end - 1)
        commands.extend(f'{"M" if i == 0 else "L"}{x[idx]:.1f},{y[idx]:.1f}'
                        for i, idx in enumerate(indices))
    return ' '.join(commands)


def write_plot(path, trial, states, residual):
    """Write an SVG of paired relative-position proxy residuals [m]."""
    colors = ("#3459a4", "#b2501d")
    labels = ("Prior", "Training candidate")
    a = states[0]
    columns = [("X position residual (m)", 0), ("Y position residual (m)", 1),
               ("Z position residual (m)", 2)]
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="650" viewBox="0 0 1000 650">',
        '<rect width="1000" height="650" fill="white"/>',
        f'<text x="75" y="38" font-family="sans-serif" font-size="20" font-weight="bold">DFKI {trial} | 30 s relative-position residual</text>',
        '<text x="75" y="62" font-family="sans-serif" font-size="13" fill="#53697b">Residuals use the release pose. The tracking offset is unknown. Gaps are omitted.</text>',
    ]
    if not np.isfinite(residual[:, :6]).any():
        svg.append('<text x="75" y="120" font-family="sans-serif" font-size="15">Initial marker alignment unavailable.</text>')
    else:
        for j, (title, component) in enumerate(columns):
            top = 100 + 155*j
            vals = residual[:, [component, component+3]]
            finite = vals[np.isfinite(vals)]
            bound = max(float(np.max(np.abs(finite))), 1.e-6)*1.1
            svg.extend([f'<text x="75" y="{top}" font-family="sans-serif" font-size="14" font-weight="bold">{title}</text>',
                        f'<line x1="90" y1="{top+62}" x2="920" y2="{top+62}" stroke="#a4b2bf"/>',
                        f'<text x="18" y="{top+18}" font-family="sans-serif" font-size="11">{bound:.2f}</text>',
                        f'<text x="18" y="{top+116}" font-family="sans-serif" font-size="11">{-bound:.2f}</text>'])
            for k in range(2):
                points = svg_path(90 + 830*a[:, 0]/30., top + 62 - 50*vals[:, k]/bound)
                svg.append(f'<path d="{points}" fill="none" stroke="{colors[k]}" stroke-width="1.6"/>')
            svg.append(f'<text x="85" y="{top+135}" font-family="sans-serif" font-size="10">0</text>')
            svg.append(f'<text x="899" y="{top+135}" font-family="sans-serif" font-size="10">30 s</text>')
    for k in range(2):
        svg.append(f'<text x="{75+180*k}" y="608" font-family="sans-serif" font-size="13" fill="{colors[k]}">{labels[k]}</text>')
    path.write_text("\n".join(svg + ["</svg>", ""]))


def write_trajectory_plot(path, trial, states, residual):
    """Plot measured and simulated relative positions on the same fixed axes."""
    a, b = states
    colors = ("#007e79", "#3459a4", "#b2501d")
    labels = ("Mocap reference", "Prior", "Training candidate")
    base = a[:, 1:4] - a[0, 1:4]
    candidate = b[:, 1:4] - b[0, 1:4]
    reference = base - residual[:, :3]
    xyz = (reference, base, candidate)
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="650" viewBox="0 0 1000 650">',
        '<rect width="1000" height="650" fill="white"/>',
        f'<text x="75" y="38" font-family="sans-serif" font-size="20" font-weight="bold">DFKI {trial} | 30 s relative trajectory</text>',
        '<text x="75" y="62" font-family="sans-serif" font-size="13" fill="#53697b">Mocap is aligned at release. The tracking offset is unknown. Reference gaps are omitted.</text>',
    ]
    if not np.isfinite(reference).any():
        svg.append('<text x="75" y="120" font-family="sans-serif" font-size="15">Initial marker alignment unavailable.</text>')
    else:
        for j, component in enumerate('XYZ'):
            top = 100 + 155*j
            values = np.column_stack([v[:, j] for v in xyz])
            finite = values[np.isfinite(values)]
            bound = max(float(np.max(np.abs(finite))), 1.e-6) * 1.1
            svg.extend([
                f'<text x="75" y="{top}" font-family="sans-serif" font-size="14" font-weight="bold">{component} displacement (m)</text>',
                f'<line x1="90" y1="{top+62}" x2="920" y2="{top+62}" stroke="#a4b2bf"/>',
                f'<text x="18" y="{top+18}" font-family="sans-serif" font-size="11">{bound:.2f}</text>',
                f'<text x="18" y="{top+116}" font-family="sans-serif" font-size="11">{-bound:.2f}</text>',
            ])
            for k in range(3):
                points = svg_path(90 + 830*a[:, 0]/30., top + 62 - 50*values[:, k]/bound)
                svg.append(f'<path d="{points}" fill="none" stroke="{colors[k]}" stroke-width="1.6"/>')
            svg.append(f'<text x="85" y="{top+135}" font-family="sans-serif" font-size="10">0</text>')
            svg.append(f'<text x="899" y="{top+135}" font-family="sans-serif" font-size="10">30 s</text>')
    for k, label in enumerate(labels):
        svg.append(f'<text x="{75+210*k}" y="608" font-family="sans-serif" font-size="13" fill="{colors[k]}">{label}</text>')
    path.write_text("\n".join(svg + ["</svg>", ""]))


def replay(args):
    bags, frozen, out, split, name, trial, start = args
    fit = blue.yaw.fit
    fit.setup_environment()
    streams = fit.streams_for(bags / trial)
    expected = max(a[0, 0] for a in streams.values()) + 1.
    if not np.isclose(start, expected, rtol=0, atol=1e-9):
        raise ValueError('Frozen replay start does not match source bags')
    replay_module = fit.cal.replay
    original = replay_module.create_runtime
    states = []

    def create(args):
        runtime = list(original(args))
        initial, steps = runtime[1], runtime[4]
        count = 0
        origin = float(initial.data.time)

        def step(*a, **kw):
            nonlocal count
            def record():
                data = initial.data
                p = initial.world_qpos_adr
                v = initial.world_qvel_adr
                states.append([float(data.time) - origin, *data.qpos[p:p+7], *data.qvel[v:v+3]])

            if count == 0:
                record()
            result = steps.run_step(*a, **kw)
            count += 1
            if count % 10 == 0:
                record()
            return result
        runtime[4] = SimpleNamespace(run_step=step)
        return runtime

    folder = out / split / name / trial
    folder.parent.mkdir(parents=True, exist_ok=True)
    log = folder.parent / f'{trial}.log'
    with patch.object(replay_module, 'create_runtime', create):
        row, _ = blue.replay_window(streams, start, folder, frozen / (name + '.json'), 'seeded', log, 30.)
    state = np.asarray(states)
    if state.shape != (3001, 11) or not np.isclose(state[-1, 0], 30., atol=1e-8):
        raise ValueError('Incomplete state trace')
    np.savetxt(folder / 'state.csv', state, delimiter=',', comments='',
               header='t_s,x_m,y_m,z_m,qw,qx,qy,qz,vx_m_s,vy_m_s,vz_m_s')
    return split, name, trial, row


def validate_inputs(raw, bags, prior, experiment, frozen, reference_manifest):
    """Require the original converted signals and frozen profiles to match."""
    contract = json.loads((frozen / 'contract.json').read_text())
    lock = json.loads((frozen / 'freeze.json').read_text())
    result = json.loads((frozen / 'result.json').read_text())
    selected = lock['selected']
    if horizon.choose(lock['training']) != selected:
        raise ValueError('Frozen training selection disagrees with its recorded scores')
    if digest(Path(horizon.__file__)) != contract['script_sha256']:
        raise ValueError('Frozen selection script changed')
    blue.yaw.check_freeze(bags, prior, experiment)
    if contract['source_sha256'] != digest(experiment / 'freeze.json'):
        raise ValueError('Prior selection changed')
    reference = json.loads(reference_manifest.read_text())
    if reference.get('archive') != 'https://zenodo.org/records/17360027':
        raise ValueError('Unexpected motion capture source')
    manifest = {(Path(row['path']).parent.name, Path(row['path']).stem): row
                for row in reference['files']}
    if result['selected'] != selected or result['deployed'] or result['regression_independent']:
        raise ValueError('Invalid frozen selection')
    if result['freeze_sha256'] != digest(frozen / 'freeze.json'):
        raise ValueError('Frozen selection changed')
    if lock['contract_sha256'] != blue.yaw.fit.digest(contract):
        raise ValueError('Frozen contract changed')
    if lock['windows_sha256'] != digest(frozen / 'training/windows.json'):
        raise ValueError('Frozen training windows changed')
    for name in ('baseline', selected):
        if digest(frozen / (name + '.json')) != contract['profiles'][name]:
            raise ValueError('Frozen profile changed')
    inputs = {}
    for trial in TRIALS:
        info = json.loads((bags / trial / 'source.json').read_text())
        if info['trial'] != trial:
            raise ValueError('Wrong source identity')
        for name, expected in info['source_sha256'].items():
            if digest(raw / trial / (name + '.csv')) != expected:
                raise ValueError(f'Source digest mismatch: {trial}/{name}')
        inputs[trial] = {name: digest(raw / trial / (name + '.csv')) for name in
                         ('pose', 'velocity', 'qtm_rov', 'pressure2', 'rc-out', 'attitude', 'battery')}
        inputs[trial]['bag'] = digest(bags / trial / (trial + '.db3'))
        for name in ('pose', 'velocity', 'qtm_rov'):
            if manifest.get((trial, name), {}).get('sha256') != inputs[trial][name]:
                raise ValueError(f'Motion reference digest mismatch: {trial}/{name}')
    return selected, contract, lock, inputs


def run(raw, bags, prior, experiment, frozen, reference_manifest, output, workers, trials):
    raw, bags, prior, experiment, frozen, reference_manifest, output = (
        x.resolve() for x in (raw, bags, prior, experiment, frozen, reference_manifest, output))
    if not 1 <= workers <= 6 or not set(trials) <= set(TRIALS) or len(set(trials)) != len(trials):
        raise ValueError('Invalid workers or trial selection')
    if any(output.is_relative_to(p) for p in (raw, bags, prior, experiment, frozen, reference_manifest.parent)):
        raise ValueError('Output must be outside all inputs')
    chosen, contract, lock, inputs = validate_inputs(raw, bags, prior, experiment, frozen, reference_manifest)
    profiles = ('baseline', chosen)
    if profiles[0] == profiles[1]:
        raise ValueError('No distinct frozen candidate')
    implementation = Path(__file__).resolve()
    implementation_hash = digest(implementation)
    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip()
    working_tree = subprocess.check_output(['git', 'status', '--porcelain'], text=True).strip()
    software = {name: version(name) for name in ('mujoco', 'newton', 'warp-lang', 'mujoco-warp')}
    output.mkdir(parents=True, exist_ok=False)
    tasks = []
    rows = {}
    for split in ('training', 'regression'):
        originals = json.loads((frozen / split / 'windows.json').read_text())
        rows[split] = originals
        for name in profiles:
            for rec in originals[name]:
                if rec['trial'] in trials:
                    tasks.append((bags, frozen, output, split, name, rec['trial'], rec['start_s']))
    if len(tasks) != 2 * len(trials):
        raise ValueError('Missing or duplicate frozen windows')
    captured = {}
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context('spawn')) as pool:
        for split, name, trial, row in pool.map(replay, tasks):
            captured[split, name, trial] = row
            print(split, name, trial, flush=True)
    summaries = {}
    for split in ('training', 'regression'):
        for trial in trials:
            if (split, profiles[0], trial) not in captured:
                continue
            starts = [captured[split, n, trial]['start_s'] for n in profiles]
            if not np.isclose(*starts, rtol=0, atol=1e-9):
                raise ValueError('Unpaired start')
            state = [np.loadtxt(output / split / n / trial / 'state.csv', delimiter=',', skiprows=1) for n in profiles]
            origin = json.loads((bags / trial / 'source.json').read_text())['time_origin_s']
            ref = mocap_reference(raw / trial, origin + starts[0] + state[0][:, 0])
            summary, residual = compare_states(state, ref)
            summary['source_start_s'] = origin + starts[0]
            for n in profiles:
                old = next(r for r in rows[split][n] if r['trial'] == trial)
                new = captured[split, n, trial]
                if old['contact_steps'] != new['contact_steps'] or not np.isclose(
                        old['history_s'], new['history_s'], atol=1e-12, rtol=0):
                    raise ValueError(f'Replayed history or contact mismatch: {trial}/{n}')
            summary['contact_steps'] = {n: captured[split, n, trial]['contact_steps'] for n in profiles}
            summary['history_s'] = {n: captured[split, n, trial]['history_s'] for n in profiles}
            summary['pressure'] = {}
            summary['angular'] = {}
            for n in profiles:
                p = np.loadtxt(output / split / n / trial / 'pressure.csv', delimiter=',', skiprows=1)
                original = np.loadtxt(frozen / split / n / 'seeded' / trial / 'pressure.csv', delimiter=',', skiprows=1)
                if p.shape != original.shape or not np.allclose(p, original, atol=1e-7, rtol=1e-8):
                    raise ValueError(f'Replayed pressure differs from frozen evidence: {trial}/{n}')
                attitude = np.loadtxt(output / split / n / trial / 'attitude.csv', delimiter=',', skiprows=1)
                rate = np.loadtxt(output / split / n / trial / 'rates.csv', delimiter=',', skiprows=1)
                for signal, observed in (('attitude', attitude), ('rates', rate)):
                    saved = np.loadtxt(frozen / split / n / 'seeded' / trial / (signal + '.csv'),
                                       delimiter=',', skiprows=1)
                    if observed.shape != saved.shape or not np.allclose(observed, saved, atol=1e-7, rtol=1e-8):
                        raise ValueError(f'Replayed {signal} differs from frozen evidence: {trial}/{n}')
                summary['angular'][n] = dict(attitude_rad=metrics(attitude[:, 1:4]),
                                              rate_rad_s=metrics(rate[:, 1:4]))
                delta = p[:, 1] - p[0, 1]
                summary['pressure'][n] = dict(rmse_pa=float(np.sqrt(np.mean(p[:, 1]**2))),
                    bias_pa=float(np.mean(p[:, 1])), relative_depth_rmse_m_by_assumed_density={
                        str(rho): float(np.sqrt(np.mean((delta/(rho*G))**2))) for rho in (1000, 1025)})
            dst = output / split / (trial + '-residual.csv')
            dst.parent.mkdir(parents=True, exist_ok=True)
            np.savetxt(dst, np.column_stack((state[0][:, 0], residual)), delimiter=',', comments='',
                header='t_s,base_dx,base_dy,base_dz,candidate_dx,candidate_dy,candidate_dz,'
                       'base_dvx,base_dvy,base_dvz,candidate_dvx,candidate_dvy,candidate_dvz,'
                       'base_body_dvx,base_body_dvy,base_body_dvz,'
                       'candidate_body_dvx,candidate_body_dvy,candidate_body_dvz')
            write_plot(output / split / (trial + '-residual.svg'), trial, state, residual)
            write_trajectory_plot(output / split / (trial + '-trajectory.svg'), trial, state, residual)
            summaries[split + '/' + trial] = summary
    # Detect mutation during the replay as well as before it.
    selected2, contract2, lock2, inputs2 = validate_inputs(raw, bags, prior, experiment, frozen, reference_manifest)
    if digest(implementation) != implementation_hash:
        raise ValueError('Audit tool changed during replay')
    if (selected2, contract2, lock2, inputs2) != (chosen, contract, lock, inputs):
        raise ValueError('Frozen inputs changed during replay')
    result = dict(revision=revision, working_tree=working_tree, python=sys.version, versions=software,
        audit_sha256=implementation_hash, selected=chosen, freeze_sha256=digest(frozen/'freeze.json'),
        reference_manifest_sha256=digest(reference_manifest), inputs=inputs,
        simulated_point='base_link free-joint origin and world linear velocity',
        reference_point='Qualisys rigid-body origin, offset from base_link not established',
        comparison='relative position aligned once at first replay sample using marker axes; world and body velocity',
        limits=['Position and velocity residuals are proxies with unknown tracked-origin lever-arm effects',
                'Previously studied regression records are not independent',
                'Depth sensitivity changes only the pressure-to-depth conversion, not the simulated density',
                'Pressure reference density was assumed, not measured',
                'Recorded PWM replay does not establish closed-loop package compatibility'],
        windows=summaries)
    (output / 'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('raw', 'bags', 'prior', 'experiment', 'frozen', 'reference_manifest', 'output'):
        parser.add_argument(arg, type=Path)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--trials', nargs='+', choices=TRIALS, default=TRIALS)
    args = parser.parse_args()
    run(**vars(args))


if __name__ == '__main__':
    main()
