"""Compare device hull forces with the production CPU wrench implementation."""

from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest
import warp as wp

from physics.warp_vehicle_hull import WarpVehicleHull
from tools.vehicle_trial import load_plant


@pytest.fixture(params=["cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA unavailable"))])
def device(request):
    return request.param


def _plant(profile):
    _, initial, _, setup, _, _ = load_plant(["--headless", "--engine", "mujoco", "--profile", profile])
    return initial, setup.physics.underwater_wrench_runtime


@pytest.mark.parametrize("profile", ["bluerov2_standard", "bluerov2_cfd"])
def test_hull_wrench_matches_cpu(device, profile):
    initial, runtime = _plant(profile)
    model, data, hyd = runtime.model, runtime.data, runtime.hydrodynamics
    current = np.array([0.12, -0.08, 0.04])
    hyd.current_field_runtime.field.config.base_velocity_world_mps[:] = current
    hyd.negative_velocity_damping = np.array([[3., 5., 7.], [45., 82., 96.]])
    hyd.buoyancy_slope_scale = 1.3
    hyd.surface_heave_damping = 2.5
    hyd.heave_damping_scale = .8
    hyd.yaw_damping_asymmetry = .3
    hull = WarpVehicleHull(runtime, np.array([0], dtype=np.int32), device)
    reaction = wp.zeros(1, dtype=wp.vec3, device=device)
    for z in (-2., -.127, -.06, 0., .06, .127, .3):
        for sign in (-1., 1.):
            data.qpos[:7] = [0.2, -.4, z, .5, .5, -.5, .5]
            data.qvel[:6] = sign * np.array([.31, -.18, .27, .2, -.4, .3])
            mj.mj_forward(model, data)
            runtime.apply(model.opt.timestep)
            expected = data.xfrc_applied[runtime.base_id].copy()
            rotation = data.xmat[runtime.base_id].reshape(3, 3)
            v, w = runtime.body_velocity_local()
            poses = wp.array(np.array([[*data.qpos[:3], *data.qpos[4:7], data.qpos[3]]], dtype=np.float32),
                             dtype=wp.transform, device=device)
            twists = wp.array(np.array([[*(rotation @ v), *(rotation @ w)]], dtype=np.float32),
                              dtype=wp.spatial_vector, device=device)
            forces = wp.zeros(1, dtype=wp.spatial_vector, device=device)
            hull.launch(SimpleNamespace(body_q=poses, body_qd=twists, body_f=forces), reaction)
            actual = forces.numpy()[0]
            np.testing.assert_allclose(actual[:3], expected[:3], rtol=1e-4, atol=.005)
            np.testing.assert_allclose(actual[3:], expected[3:], rtol=1e-4, atol=.001)
            assert 0 <= hull.fractions.numpy()[0] <= 1


def test_rejects_unsupported_added_mass_and_duplicate_ids(device):
    _, runtime = _plant("bluerov2_standard")
    runtime.hydrodynamics.added_mass_diag[0] = runtime.model.body_mass[runtime.base_id] * 2
    with pytest.raises(ValueError, match="stability"):
        WarpVehicleHull(runtime, np.array([0]), device)
    runtime.hydrodynamics.added_mass_diag[0] = 0
    with pytest.raises(ValueError, match="distinct"):
        WarpVehicleHull(runtime, np.array([0, 0]), device)


def test_reaction_torque_adds_once_and_preserves_existing_forces(device):
    _, runtime = _plant("bluerov2_standard")
    hull = WarpVehicleHull(runtime, np.array([0]), device)
    pose = wp.array(np.array([[0, 0, 1., 0, 0, 0, 1]], np.float32), dtype=wp.transform, device=device)
    twist = wp.zeros(1, dtype=wp.spatial_vector, device=device)
    existing = np.array([[1, 2, 3, 4, 5, 6]], dtype=np.float32)
    forces = wp.array(existing, dtype=wp.spatial_vector, device=device)
    reaction = wp.array(np.array([[.2, -.3, .4]], np.float32), dtype=wp.vec3, device=device)
    hull.launch(SimpleNamespace(body_q=pose, body_qd=twist, body_f=forces), reaction)
    np.testing.assert_allclose(forces.numpy()[0], existing[0] + [0, 0, 0, .2, -.3, .4], atol=1e-6)


def test_worlds_have_independent_currents_and_leave_other_bodies_untouched(device):
    _, runtime = _plant("bluerov2_standard")
    hull = WarpVehicleHull(runtime, np.array([1, 3]), device)
    hull.currents.assign(np.array([[0., 0., 0.], [.5, 0., 0.]], dtype=np.float32))
    pose = wp.array(np.array([[0, 0, -2, 0, 0, 0, 1]] * 4, np.float32), dtype=wp.transform, device=device)
    twist = wp.zeros(4, dtype=wp.spatial_vector, device=device)
    initial = np.ones((4, 6), dtype=np.float32)
    forces = wp.array(initial, dtype=wp.spatial_vector, device=device)
    reaction = wp.zeros(2, dtype=wp.vec3, device=device)
    hull.launch(SimpleNamespace(body_q=pose, body_qd=twist, body_f=forces), reaction)
    result = forces.numpy()
    np.testing.assert_array_equal(result[[0, 2]], initial[[0, 2]])
    assert result[3, 0] > result[1, 0]
    assert hull.fractions.numpy().tolist() == pytest.approx([1., 1.])


def test_newton_state_and_cuda_graph_match_uncaptured():
    if not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    import newton
    from newton.solvers import SolverMuJoCo
    from pathlib import Path

    _, runtime = _plant("bluerov2_standard")
    scene = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    builder = newton.ModelBuilder()
    SolverMuJoCo.register_custom_attributes(builder)
    builder.add_mjcf(str(scene), ctrl_direct=True)
    hull_id = next(i for i, name in enumerate(builder.body_label) if name.endswith("/base_link"))
    model = builder.finalize(device="cuda:0")
    state = model.state()
    newton.eval_fk(model, state.joint_q, state.joint_qd, state)
    hull = WarpVehicleHull(runtime, np.array([hull_id], np.int32), "cuda:0")
    reaction = wp.zeros(1, dtype=wp.vec3, device="cuda:0")
    state.clear_forces()
    hull.launch(state, reaction)
    expected = state.body_f.numpy().copy()
    with wp.ScopedCapture(device="cuda:0") as capture:
        state.clear_forces()
        hull.launch(state, reaction)
    wp.capture_launch(capture.graph)
    np.testing.assert_allclose(state.body_f.numpy(), expected, rtol=1e-5, atol=1e-5)


@pytest.mark.parametrize("profile", ["bluerov2_displacement", "bluerov2_cad"])
def test_compound_displacement_matches_cpu(device, profile):
    _, runtime = _plant(profile)
    model, data = runtime.model, runtime.data
    hull = WarpVehicleHull(runtime, np.array([0], dtype=np.int32), device)
    reaction = wp.zeros(1, dtype=wp.vec3, device=device)
    for z in (-2., -.1, 0., .1, 2.):
        q = np.array([.89, .17, -.26, .08]) if z == 0. else np.array([.5, .5, -.5, .5])
        data.qpos[:7] = [0., 0., z, *(q / np.linalg.norm(q))]
        data.qvel[:6] = [.1, -.1, .2, .15, -.2, .1]
        mj.mj_forward(model, data)
        runtime.apply(model.opt.timestep)
        expected = data.xfrc_applied[runtime.base_id].copy()
        rotation = data.xmat[runtime.base_id].reshape(3, 3)
        velocity, angular = runtime.body_velocity_local()
        pose = wp.array(np.array([[*data.qpos[:3], *data.qpos[4:7], data.qpos[3]]], np.float32),
                        dtype=wp.transform, device=device)
        twist = wp.array(np.array([[*(rotation @ velocity), *(rotation @ angular)]], np.float32),
                         dtype=wp.spatial_vector, device=device)
        forces = wp.zeros(1, dtype=wp.spatial_vector, device=device)
        hull.launch(SimpleNamespace(body_q=pose, body_qd=twist, body_f=forces), reaction)
        actual = forces.numpy()[0]
        np.testing.assert_allclose(actual[:3], expected[:3], rtol=1e-4, atol=.005)
        np.testing.assert_allclose(actual[3:], expected[3:], rtol=1e-4, atol=.001)
