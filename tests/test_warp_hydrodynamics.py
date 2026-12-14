"""Numerical parity of opt-in Warp hull loads and the unchanged NumPy model."""

from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import pytest

wp = pytest.importorskip("warp")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "uuv_mujoco"))
from physics.sim_profile_helpers import build_sim_profile, load_sim_profiles
from physics.warp_hydrodynamics import WarpHydrodynamicsBatch
from sim.physics.distributed_hydrodynamics import DistributedHullHydrodynamics


@pytest.fixture
def model():
    profiles, _ = load_sim_profiles(Path(__file__).parent / "fixtures/water_profiles.json")
    cfg = DistributedHullHydrodynamics.from_profile(build_sim_profile(profiles, "research_pool_distributed")).config
    axes = np.zeros((cfg.patch_count, 3))
    # Existing model requires ellipsoid rows to be volume-only patches.
    rows = np.flatnonzero(cfg.volume_shares_m3 > 0)
    axes[rows] = [0.2, 0.1, 0.05]
    areas = cfg.areas_m2.copy()
    areas[rows] = 0
    return DistributedHullHydrodynamics(replace(cfg, areas_m2=areas, buoyancy_ellipsoid_half_axes_m=axes, residual_linear_damping=np.arange(6) + 0.1, residual_quadratic_damping=np.arange(6) + 0.2, residual_restoring_stiffness_nm_per_rad=np.array([2., 3., 0.])))


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
@pytest.mark.parametrize("limited", [False, True])
@pytest.mark.parametrize("ellipsoids", [False, True])
def test_numpy_parity_and_reused_buffers(model, device, limited, ellipsoids):
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA device unavailable")
    if not ellipsoids:
        model = DistributedHullHydrodynamics(replace(model.config, buoyancy_ellipsoid_half_axes_m=None))
    if limited:
        model = DistributedHullHydrodynamics(replace(model.config, max_relative_speed_mps=.1, max_patch_force_n=.01, max_total_force_n=.02, max_total_torque_nm=.001))
    rng = np.random.default_rng(312)
    size = 12
    batch = WarpHydrodynamicsBatch(model.config, size, device)
    positions = rng.normal(size=(size, 3)); positions[:, 2] = np.tile([-3, -.05, .05, 3], 3)
    rotations = np.empty((size, 3, 3))
    for i in range(size):
        q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
        q[:, 0] *= np.linalg.det(q)
        rotations[i] = q
    velocities = rng.normal(size=(size, 3))
    angular = rng.normal(size=(size, 3))
    references = rng.normal(size=(size, 3)) * .03
    # Spatially varying samples are supplied once, rather than queried per kernel.
    patch_world = positions[:, None, :] + np.einsum("bij,pj->bpi", rotations, model.config.positions_body_m)
    currents = .1 + patch_world * .01
    surfaces = .01 * np.sin(patch_world[:, :, 0])
    reference_current = .1 + (positions + np.einsum("bij,bj->bi", rotations, references)) * .01
    batch.assign(positions=positions, rotations=rotations, velocities=velocities, angular=angular, references=references, currents=currents, surfaces=surfaces, reference_current=reference_current)
    pointers = [getattr(batch, n).ptr for n in ("forces", "torques", "fractions", "dynamic")]
    expected = []
    for i in range(size):
        expected.append(model.evaluate(body_position_world_m=positions[i], rotation_world_from_body=rotations[i], linear_velocity_world_mps=velocities[i], angular_velocity_world_radps=angular[i], current_world_mps=lambda p, t: .1 + p * .01, surface_height_world_m=lambda p, t: .01 * np.sin(p[0]), wrench_reference_position_body_m=references[i]))
    for _ in range(2):
        batch.launch()
        wp.synchronize_device(batch.device)
        np.testing.assert_allclose(batch.forces.numpy(), [x.force_world_n for x in expected], rtol=2e-11, atol=2e-10)
        np.testing.assert_allclose(batch.torques.numpy(), [x.torque_world_nm for x in expected], rtol=2e-11, atol=2e-10)
        np.testing.assert_allclose(batch.fractions.numpy(), [x.submerged_fractions for x in expected], rtol=2e-12, atol=2e-12)
        np.testing.assert_allclose(batch.safety.numpy(), [x.safety_scale for x in expected], rtol=2e-11, atol=2e-12)
    assert pointers == [getattr(batch, n).ptr for n in ("forces", "torques", "fractions", "dynamic")]


def test_invalid_inputs_are_rejected_before_partial_upload(model):
    for size in (0, -1, True, 1.5):
        with pytest.raises(ValueError):
            WarpHydrodynamicsBatch(model.config, size)
    batch = WarpHydrodynamicsBatch(model.config)
    for values in ({"positions": [[0, 0, np.nan]]}, {"rotations": np.zeros((1, 3, 3))}, {"currents": [[0, 0, 0]]}, {"unknown": 0}):
        with pytest.raises(ValueError):
            batch.assign(**values)
    original = batch.positions.numpy().copy()
    with pytest.raises(ValueError):
        batch.assign(positions=[[1, 2, 3]], surfaces=[[np.nan]])
    np.testing.assert_array_equal(batch.positions.numpy(), original)
