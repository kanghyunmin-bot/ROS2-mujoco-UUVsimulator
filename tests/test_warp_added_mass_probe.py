"""Offline numerical parity only. These tests do not exercise solver feedback."""

from types import SimpleNamespace

import numpy as np
import pytest
import warp as wp

from physics.hull import diagonal_wrench
from physics.hydrodynamics_math import added_mass_coriolis
from physics.warp_vehicle_hull import WarpAddedMassProbe, WarpVehicleHull
from sim.runtime.underwater_relative_acceleration import update_relative_acceleration
from tools.vehicle_trial import load_plant


@pytest.fixture(params=["cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA unavailable"))])
def device(request):
    return request.param


@pytest.mark.parametrize("full", [False, True])
def test_probe_matches_cpu_history_and_coriolis(device, full):
    generator = np.random.default_rng(203)
    diagonal = np.array([.5, .4, .3, .1, .2, .15])
    factor = generator.normal(size=(6, 6)) * .06
    added = factor.T @ factor if full else diagonal
    matrix = added if full else np.diag(added)
    probe = WarpAddedMassProbe(np.diag([10., 10., 10., 2., 2., 2.]), added, 2, device)
    assert probe.spectral_radius < 1
    runtimes = [SimpleNamespace(use_custom_hydrodynamics=True,
                                hydrodynamics=SimpleNamespace(fossen_residual_added_mass_active=False),
                                data=SimpleNamespace(time=0.), prev_rel_nu_body=np.zeros(6),
                                prev_rel_nu_valid=False, prev_rel_sample_time_s=float("nan")) for _ in range(2)]
    # Exercise initial seed, continuous updates, pause, discontinuous gap,
    # backward time and independent hold-release resets.
    times_seq = [[0., 0.], [.01, .01], [.02, .02], [.02, .03], [.1, .04], [.09, .05], [.10, .06],
                 [float("nan"), .07], [.11, .08]]
    release_seq = [[0, 0], [0, 0], [0, 1], [0, 0], [0, 0], [0, 0], [1, 0], [0, 0], [0, 0]]
    for index, (timestamps, releases) in enumerate(zip(times_seq, release_seq)):
        velocity = generator.normal(size=(2, 6))
        fractions = np.array([1., 0.35])
        dt = 0. if index == 3 else .01
        expected = []
        for i, runtime in enumerate(runtimes):
            runtime.data.time = timestamps[i]
            if releases[i]:
                runtime.prev_rel_nu_valid = False
            acc = update_relative_acceleration(runtime, velocity[i], dt)
            if full:
                wrench = -matrix @ acc - added_mass_coriolis(matrix, velocity[i]) @ velocity[i]
            else:
                wrench = diagonal_wrench(velocity[i], acc, np.zeros(6), np.zeros(6), added)
            expected.append(wrench * fractions[i])
        probe.launch(wp.array(velocity, dtype=wp.float64, ndim=2, device=device),
                     wp.array(timestamps, dtype=wp.float64, device=device),
                     wp.array(fractions, dtype=wp.float64, device=device),
                     wp.array(releases, dtype=wp.int32, device=device), dt)
        np.testing.assert_allclose(probe.output.numpy(), expected, rtol=1e-11, atol=1e-10)


def test_coriolis_work_is_zero_for_full_matrix(device):
    generator = np.random.default_rng(34)
    factor = generator.normal(size=(6, 6))
    matrix = factor.T @ factor
    velocity = generator.normal(size=(3, 6))
    probe = WarpAddedMassProbe(np.ones(6) * 10, matrix, 3, device)
    probe.launch(wp.array(velocity, dtype=wp.float64, ndim=2, device=device),
                 wp.zeros(3, dtype=wp.float64, device=device),
                 wp.array(np.ones(3), dtype=wp.float64, device=device),
                 wp.zeros(3, dtype=wp.int32, device=device), .01)
    wrench = probe.output.numpy()
    np.testing.assert_allclose(np.sum(velocity * wrench, axis=1), 0, atol=1e-12)


def test_probe_rejects_invalid_inertia(device):
    with pytest.raises(ValueError):
        WarpAddedMassProbe(np.ones(6), np.array([-1., 0, 0, 0, 0, 0]), 1, device)
    with pytest.raises(ValueError):
        WarpAddedMassProbe(np.ones(6), np.triu(np.ones((6, 6))), 1, device)


def test_live_hull_rejects_unsafe_added_mass(device):
    _, _, _, setup, _, _ = load_plant(["--headless", "--engine", "mujoco", "--profile", "bluerov2_standard"])
    runtime = setup.physics.underwater_wrench_runtime
    runtime.hydrodynamics.added_mass_diag[0] = runtime.model.body_mass[runtime.base_id] * 2.
    with pytest.raises(ValueError, match="stability"):
        WarpVehicleHull(runtime, np.array([0]), device)
