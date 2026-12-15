"""Check arbitrary motor counts and GPU/CPU reduced-order trajectory agreement."""
import numpy as np
import pytest
import warp as wp

from custom_cuda_screen import _rollout, variants
from real2sim_fit import _motor_wrench, _simulate


def trajectories(device, count):
    names = [f'motor{i}' for i in range(count)]
    motors = np.column_stack([np.sin(np.arange(120)*.04 + i)*2 for i in range(count)])
    geometry = np.random.default_rng(count).normal(0., .1, (count, 6))
    thrusters = [{'name': name, 'kind': 'horizontal' if i % 2 else 'vertical'}
                 for i, name in enumerate(names)]
    profile = {'linear_damping_linear': [2., 3., 4.], 'linear_damping_angular': [.3, .4, .5],
               'quadratic_damping_linear': [1., 2., 3.], 'quadratic_damping_angular': [.2, .3, .4],
               'buoyancy_scale': 1.01, 'cob_x_offset': .01, 'cob_y_offset': -.005,
               'cob_z_offset': .02, 'yaw_torque_scale': .7,
               'thruster_direct_gain_scales': {n: .8 + i * .03 for i, n in enumerate(names)}}
    candidates = np.stack([v for _, v in variants(profile, names)])
    initial = np.array([.1, -.2, .05, -.04, .03, -.07, 2., .1, -.2, .3])
    mass, inertia, com = 12., np.array([.15, .21, .25]), np.array([.01, -.02, .03])
    def a(values):
        return wp.array(values, dtype=wp.float64, device=device)
    out = wp.empty((len(candidates), len(motors), 10), dtype=wp.float64, device=device)
    horizontal = wp.array(np.array([t['kind'] == 'horizontal' for t in thrusters], dtype=np.int32), dtype=int, device=device)
    wp.launch(_rollout, len(candidates), [a(initial), a(motors), a(geometry), horizontal, a(candidates),
                                        a(inertia), a(com), wp.float64(mass), wp.float64(9.81), out], device=device)
    actual = out.numpy()
    for index, candidate in enumerate(candidates):
        wrench = _motor_wrench(motors, geometry, candidate[16:16+count], thrusters, candidate[15], {})
        expected = _simulate(initial, wrench, candidate, mass, inertia, com)
        np.testing.assert_allclose(actual[index], expected, rtol=1.e-9, atol=1.e-9)
    assert not np.array_equal(actual[0], actual[-1])


@pytest.mark.parametrize('count', [1, 3, 8])
def test_warp_cpu_matches_reduced_model(count):
    trajectories('cpu', count)


@pytest.mark.parametrize('count', [1, 3, 8])
def test_cuda_matches_reduced_model(count):
    if not wp.is_cuda_available():
        pytest.skip('CUDA device unavailable')
    trajectories('cuda:0', count)


def test_cuda_screen_builds_imported_vehicle(tmp_path):
    """Exercise the real ROS bag importer, GPU screen and native holdout replay."""
    if not wp.is_cuda_available():
        pytest.skip('CUDA device unavailable')
    import json
    from pathlib import Path
    import subprocess
    import sys

    from tools.vehicle_example import create
    from tools.vehicle_package import prepare

    inputs, package, output = (tmp_path / x for x in ('source', 'package', 'out'))
    create(inputs)
    prepare(inputs, package, 'import')
    runner = Path(__file__).resolve().parents[1] / 'uuv_mujoco/real2sim/real2sim_auto.py'
    result = subprocess.run([sys.executable, str(runner), 'run', str(package), '--output', str(output),
                             '--headless', '--device', 'cuda', '--jobs', '2', '--max-evaluations', '2'],
                            capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads((output / 'report.json').read_text())
    screen = report['fit']['cuda_screen']
    assert screen['motor_order'] == ['port', 'starboard', 'lift']
    assert screen['candidates'] > 1 and screen['vehicle_steps'] > 0
    assert screen['maximum_cpu_state_difference'] < 1.e-5
    assert len(screen['selected']) == 2
    assert all(label in report['fit']['native_selection']['candidates'] for label in screen['selected'])
    assert report['fit']['native_selection']['training_only']
    assert all(set(v['trials']) == {'pulse'} for v in report['fit']['native_selection']['candidates'].values())
    assert report['trials']['turn']['split'] == 'holdout'
