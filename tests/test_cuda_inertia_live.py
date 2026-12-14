"""Synthetic diagonal added-mass parity, not physical coefficient validation."""
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest
import warp as wp

from physics.warp_vehicle_hull import WarpVehicleHull
from sim.runtime.underwater_relative_acceleration import reset_relative_acceleration_history
from tools.vehicle_trial import load_plant


@pytest.fixture(params=["cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA unavailable"))])
def device(request):
    return request.param


def plant():
    _, _, _, setup, _, _ = load_plant(["--headless", "--engine", "mujoco", "--profile", "bluerov2_standard"])
    return setup.physics.underwater_wrench_runtime


def test_live_wrench_and_history_matches_cpu(device):
    runtime = plant()
    runtime.hydrodynamics.added_mass_diag[:] = [.3, .2, .4, .001, .002, .001]
    hull = WarpVehicleHull(runtime, np.array([0]), device)
    d, model = runtime.data, runtime.model
    pose = wp.array(np.array([[0, 0, -.05, .5, -.5, .5, .5]], np.float32), dtype=wp.transform, device=device)
    twist = wp.zeros(1, dtype=wp.spatial_vector, device=device)
    forces = wp.zeros(1, dtype=wp.spatial_vector, device=device)
    reaction = wp.zeros(1, dtype=wp.vec3, device=device)
    state = SimpleNamespace(body_q=pose, body_qd=twist, body_f=forces)
    for index, (stamp, reseed) in enumerate([(0., True), (.0005, False), (.001, False), (.001, True), (.0015, False)]):
        d.time = stamp
        d.qpos[:7] = [0, 0, -.05, .5, .5, -.5, .5]
        d.qvel[:6] = [.1 + index*.001, -.2, .3, .01, -.02, .03 + index*.0001]
        mj.mj_forward(model, d)
        if reseed:
            reset_relative_acceleration_history(runtime)
        runtime.apply(model.opt.timestep)
        expected = d.xfrc_applied[runtime.base_id].copy()
        rot = d.xmat[runtime.base_id].reshape(3, 3)
        v, w = runtime.body_velocity_local()
        twist.assign(np.array([[*(rot @ v), *(rot @ w)]], np.float32))
        forces.zero_()
        hull.set_history_interval(0. if reseed else .0005)
        hull.launch(state, reaction)
        np.testing.assert_allclose(forces.numpy()[0, :3], expected[:3], atol=.005, rtol=1e-4)
        np.testing.assert_allclose(forces.numpy()[0, 3:], expected[3:], atol=.001, rtol=1e-4)


def test_multiple_worlds_and_unstable_mass_rejected(device):
    runtime = plant()
    runtime.hydrodynamics.added_mass_diag[0] = .2
    with pytest.raises(ValueError, match="one world"):
        WarpVehicleHull(runtime, np.array([0, 1]), device)
    runtime.hydrodynamics.added_mass_diag[0] = runtime.model.body_mass[runtime.base_id] * 2
    with pytest.raises(ValueError, match="stability"):
        WarpVehicleHull(runtime, np.array([0]), device)


def test_interval_is_required_for_each_uncaptured_launch(device):
    runtime = plant()
    runtime.hydrodynamics.added_mass_diag[0] = .2
    hull = WarpVehicleHull(runtime, np.array([0]), device)
    pose = wp.array(np.array([[0, 0, -2, 0, 0, 0, 1]], np.float32), dtype=wp.transform, device=device)
    state = SimpleNamespace(body_q=pose, body_qd=wp.zeros(1, dtype=wp.spatial_vector, device=device),
                            body_f=wp.zeros(1, dtype=wp.spatial_vector, device=device))
    reaction = wp.zeros(1, dtype=wp.vec3, device=device)
    with pytest.raises(ValueError, match="history interval"):
        hull.launch(state, reaction)
    np.testing.assert_array_equal(state.body_f.numpy(), np.zeros((1, 6)))
    hull.set_history_interval(0.)
    hull.launch(state, reaction)
    with pytest.raises(ValueError, match="history interval"):
        hull.launch(state, reaction)


def test_driver_history_handles_pause_release_and_time_discontinuity(monkeypatch):
    from physics.newton_cuda_step import NewtonCudaStep
    recorded, seeds = [], []
    hull = SimpleNamespace(set_history_interval=recorded.append)
    driver = NewtonCudaStep.__new__(NewtonCudaStep)
    driver.plant = SimpleNamespace(dt=.0005, hull=hull, seed=lambda data: seeds.append(data.time))
    driver.wrench = SimpleNamespace(initial_depth_hold={"active": False})
    driver.was_held = True
    driver._inertia_previous_time = None
    driver._inertia_paused = False
    monkeypatch.setattr(NewtonCudaStep, "prepare", lambda self, data, due, dt: setattr(self, "was_held", self.wrench.initial_depth_hold["active"]))
    data = SimpleNamespace(time=0.)
    driver._prepare_with_inertia(data, False, 0.)
    data.time = .0005
    driver._prepare_with_inertia(data, False, 0.)
    driver.plant.hull.added_mass_active = True
    driver.pause_inertia_history()
    data.time = .001
    driver._prepare_with_inertia(data, False, 0.)
    driver.wrench.initial_depth_hold["active"] = True
    data.time = .0015
    driver._prepare_with_inertia(data, False, 0.)
    driver.wrench.initial_depth_hold["active"] = False
    data.time = .002
    driver._prepare_with_inertia(data, False, 0.)
    data.time = .001
    with pytest.raises(ValueError, match="clock discontinuity"):
        driver._prepare_with_inertia(data, False, 0.)
    assert recorded == pytest.approx([0, .0005, 0, .0005, 0])
    assert seeds == []


@pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA unavailable")
@pytest.mark.parametrize("graph", [False, True])
def test_live_cuda_integrator_matches_cpu_for_synthetic_mass(graph):
    from pathlib import Path
    from physics.newton_cuda_step import NewtonCudaStep

    cases = []
    for _ in range(2):
        _, initial, _, setup, steps, _ = load_plant(["--headless", "--engine", "mujoco", "--profile", "bluerov2_standard"])
        setup.physics.underwater_wrench_runtime.hydrodynamics.added_mass_diag[:] = [.3, .2, .4, .001, .002, .001]
        initial.data.qvel[:6] = [.05, -.03, .02, .01, -.01, .02]
        mj.mj_forward(initial.model, initial.data)
        cases.append((initial, setup.physics, steps))
    initial, physics, steps = cases[1]
    scene = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    driver = NewtonCudaStep(mj, initial.model, initial.data, scene, physics, graph=graph)
    steps.step_runtime.mujoco = driver
    for index in range(12):
        if index == 5:
            cases[0][2].run_step(True, publish_ros=False)
            cases[1][2].run_step(True, publish_ros=False)
        cases[0][2].run_step(False, publish_ros=False)
        cases[1][2].run_step(False, publish_ros=False)
        cpu, gpu = cases[0][0].data, cases[1][0].data
        np.testing.assert_allclose(gpu.qpos[:7], cpu.qpos[:7], atol=2e-4, rtol=1e-4)
        np.testing.assert_allclose(gpu.qvel[:6], cpu.qvel[:6], atol=2e-3, rtol=1e-4)
    assert driver.plant.steps == 12
    assert bool(driver.plant.graphs) is graph


@pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA unavailable")
@pytest.mark.parametrize("graph", [False, True])
def test_live_added_mass_short_contact_is_finite(graph):
    from pathlib import Path
    from physics.newton_cuda_step import NewtonCudaStep

    _, initial, _, setup, steps, _ = load_plant(["--headless", "--engine", "mujoco", "--profile", "bluerov2_standard"])
    setup.physics.underwater_wrench_runtime.hydrodynamics.added_mass_diag[:] = [.3, .2, .4, .001, .002, .001]
    initial.data.qpos[2] = float(np.float32(-4.91))
    initial.data.qvel[2] = -.05
    mj.mj_forward(initial.model, initial.data)
    scene = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    driver = NewtonCudaStep(mj, initial.model, initial.data, scene, setup.physics, graph=graph)
    steps.step_runtime.mujoco = driver
    contacts = 0
    for _ in range(40):
        steps.run_step(False, publish_ros=False)
        contacts += initial.data.ncon > 0
        assert np.isfinite(initial.data.qpos).all() and np.isfinite(initial.data.qvel).all()
    assert contacts > 0
