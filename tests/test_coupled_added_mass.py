"""Free-motion regressions for full spatial added inertia. No live interfaces."""
import json
import time
from dataclasses import replace

import mujoco as mj
import numpy as np
import pytest

from tools.vehicle_trial import PLANT, load_plant


def _load(tmp_path, added, mode=None, engine="mujoco", *, options=(), **overrides):
    profiles = json.loads((PLANT / "config/sim_profiles_bluerov2.json").read_text())
    config = profiles["bluerov2_standard"]
    for order in ("linear", "quadratic"):
        for axis in ("linear", "angular"):
            config[f"{order}_damping_{axis}"] = [0.] * 3
    matrix = dict(active=True, calibration_status="synthetic", provenance="unit test",
                  added_mass_6x6=added.tolist(),
                  linear_damping_6x6=np.zeros((6, 6)).tolist(),
                  quadratic_damping_6x6=np.zeros((6, 6)).tolist())
    if mode is not None:
        matrix["added_mass_feedback"] = mode
    config.update(buoyancy_scale=1.01, hydrodynamic_matrices=matrix, **overrides)
    profile = tmp_path / "inertia.json"
    profile.write_text(json.dumps({"probe": config}))
    _, initial, _, setup, steps, _ = load_plant([
        "--headless", "--engine", engine, "--profile", "probe",
        "--profile-file", str(profile), "--initial-depth-m", "2",
        "--hold-initial-depth-until-release", *options,
    ])
    plant = setup.physics.sitl_servo_runtime
    plant.on_packet([1500] * 6)
    assert initial.initial_depth_runtime.release("offline inertia test")
    return initial, setup.physics.underwater_wrench_runtime, plant, steps


def _advance(plant, steps):
    plant.last_wall["value"] = time.monotonic()
    steps.run_step(False, publish_ros=False)


def _cross_axis():
    added = np.zeros((6, 6))
    added[0, 0] = added[2, 2] = 7.
    added[0, 2] = added[2, 0] = 6.
    return added


@pytest.mark.parametrize("added", [np.diag([0., 0., 16., 0., 0., 0.]), _cross_axis()])
def test_previous_step_rejects_nondecaying_modes_at_setup(tmp_path, added):
    with pytest.raises(ValueError, match="added.mass feedback"):
        _load(tmp_path, added)


@pytest.mark.parametrize("mode", ["unknown", True, 0, ["coupled"]])
def test_invalid_feedback_does_not_silently_select_legacy(tmp_path, mode):
    with pytest.raises(ValueError, match="added_mass_feedback"):
        _load(tmp_path, np.eye(6) * .01, mode)


@pytest.mark.parametrize("engine", ["mujoco", "newton-mujoco"])
@pytest.mark.parametrize("added", [0., 1., 16.])
def test_heave_uses_effective_mass_on_first_and_later_ticks(tmp_path, engine, added):
    A = np.diag([0., 0., added, 0., 0., 0.])
    initial, runtime, plant, steps = _load(tmp_path, A, "coupled", engine)
    model, data = initial.model, initial.data
    mass = model.body_subtreemass[runtime.base_id]
    expected = .01 * mass * abs(model.opt.gravity[2]) / (mass + added)
    for _ in range(25):
        before = data.qvel[2]
        _advance(plant, steps)
        measured = (data.qvel[2] - before) / model.opt.timestep
        assert measured == pytest.approx(expected, abs=2.e-6)
        assert runtime.last_full_matrix_wrench_body[2] == pytest.approx(-added * expected, abs=1.e-6)
        assert not data.ncon


def test_stable_legacy_keeps_history_semantics(tmp_path):
    A = np.diag([0., 0., 1., 0., 0., 0.])
    initial, runtime, plant, steps = _load(tmp_path, A)
    _advance(plant, steps)
    np.testing.assert_array_equal(runtime.last_full_matrix_wrench_body, 0.)
    a = initial.data.qvel[2] / initial.model.opt.timestep
    _advance(plant, steps)
    assert runtime.last_full_matrix_wrench_body[2] == pytest.approx(-a)


def test_symmetric_coupling_does_not_reuse_last_step_acceleration(tmp_path):
    A = _cross_axis()
    initial, runtime, plant, steps = _load(tmp_path, A, "coupled")
    m, d = initial.model, initial.data
    runtime.prev_rel_nu_valid = True
    runtime.prev_rel_nu_body[:] = 4.
    runtime.prev_rel_sample_time_s = d.time - m.opt.timestep
    _advance(plant, steps)
    mass = m.body_subtreemass[runtime.base_id]
    expected = np.linalg.solve(np.eye(3) * mass + A[:3, :3], [0., 0., .01 * mass * 9.81])
    np.testing.assert_allclose(d.qvel[:3] / m.opt.timestep, expected, atol=1.e-5)
    np.testing.assert_allclose(runtime.last_full_matrix_wrench_body[:3], -A[:3, :3] @ expected, atol=1.e-6)


def test_no_unadvertised_surface_or_contact_fallback(tmp_path):
    initial, runtime, _, _ = _load(tmp_path, _cross_axis(), "coupled")
    for height, reason in [(0., "immersion"), (-4.93, "contact")]:
        initial.data.qpos[2] = height
        mj.mj_forward(initial.model, initial.data)
        assert bool(initial.data.ncon) == (reason == "contact")
        with pytest.raises(ValueError, match=reason):
            runtime.apply(initial.model.opt.timestep)


def test_moving_com_matches_actual_acceleration_with_all_current_loads(tmp_path):
    # Noncommuting linear/angular coupling, off-origin COM, current, reaction
    # torque and nonzero site controls catch ordering and reference-point bugs.
    factor = np.diag([3., 4., 1., .4, .5, .6])
    factor[0, 4], factor[1, 5], factor[2, 3] = .2, -.1, .12
    A = factor.T @ factor
    current = np.array([.12, -.05, .02])
    initial, rt, _, _ = _load(tmp_path, A, "coupled", current_world=current.tolist())
    m, d = initial.model, initial.data
    matrix = rt.hydrodynamics.full_matrix_hydrodynamics
    matrix.config = replace(matrix.config, linear_damping_6x6=np.eye(6) * .1,
                            quadratic_damping_6x6=np.eye(6) * .2)
    d.ctrl[:] = [1., -2., 2., 1.1, .8, 1.2]
    rt.thruster_actuator_runtime.last_reaction_torque_body = np.array([.11, .09, -.14])
    d.qpos[3:7] = np.array([.86, -.22, .19, .24]) / np.linalg.norm([.86, -.22, .19, .24])
    d.qvel[:6] = [.43, -.26, .16, -.12, .32, .16]
    mj.mj_forward(m, d)
    assert not d.nefc
    previous = np.r_[d.time, d.qpos, d.qvel, d.qacc, d.ctrl]
    rt.apply(m.opt.timestep)
    np.testing.assert_array_equal(previous, np.r_[d.time, d.qpos, d.qvel, d.qacc, d.ctrl])
    mj.mj_forward(m, d)
    rotation = d.xmat[rt.base_id].reshape(3, 3)
    u = rotation.T @ (d.qvel[:3] - current)
    w, alpha = d.qvel[3:6], d.qacc[3:6]
    arm = m.body_ipos[rt.base_id]
    velocity = np.r_[u + np.cross(w, arm), w]
    derivative = np.r_[rotation.T @ d.qacc[:3] - np.cross(w, u) + np.cross(alpha, arm), alpha]
    expected = matrix.wrench_body(velocity, derivative)
    np.testing.assert_allclose(rt.last_full_matrix_wrench_body, expected, atol=1.e-10, rtol=1.e-9)
    # Pausing or holding does not inject an inertia impulse on release.
    first = rt.last_full_matrix_wrench_body.copy()
    rt.apply(0.)
    np.testing.assert_array_equal(rt.last_full_matrix_wrench_body, 0.)
    rt.initial_depth_hold["active"] = True
    rt.apply(m.opt.timestep)
    np.testing.assert_array_equal(rt.last_full_matrix_wrench_body, 0.)
    rt.initial_depth_hold["active"] = False
    rt.apply(m.opt.timestep)
    np.testing.assert_allclose(rt.last_full_matrix_wrench_body, first, atol=1.e-11)


def test_coupled_wrench_limit_and_invalid_mobility_are_rejected(tmp_path):
    initial, rt, _, _ = _load(tmp_path, _cross_axis(), "coupled")
    fluid = rt.hydrodynamics.full_matrix_hydrodynamics
    fluid.config = replace(fluid.config, max_force_n=.0001)
    with pytest.raises(ValueError, match="wrench limit"):
        rt.apply(initial.model.opt.timestep)
    for bad in (-np.eye(6), np.triu(np.ones((6, 6))), np.full((6, 6), np.nan)):
        with pytest.raises(ValueError):
            fluid.coupled_wrench_body(np.zeros(6), np.ones(6), bad)


@pytest.mark.parametrize("mode", ["coupled", "previous_step"])
def test_planar_memory_cannot_duplicate_matrix_mass(tmp_path, mode):
    initial, rt, _, _ = _load(tmp_path, .01 * _cross_axis(), mode)
    rt.planar_fluid_memory = object()
    with pytest.raises(ValueError, match="memory conflicts"):
        rt.apply(initial.model.opt.timestep)


@pytest.mark.parametrize("config", [
    dict(current_field=dict(active=True, calibration_status="synthetic",
                            gradient_per_s=(.01 * np.eye(3)).tolist())),
    dict(free_surface=dict(mode="flat", calibration_status="synthetic",
                           provenance="unit test")),
])
def test_coupled_rejects_environment_overrides_at_setup(tmp_path, config):
    with pytest.raises(ValueError, match="steady uniform current"):
        _load(tmp_path, _cross_axis(), "coupled", **config)


def test_off_diagonal_solution_matches_direct_inertia_balance(tmp_path):
    # Compare a six-axis oblique mobility with a direct effective mass solve.
    _, rt, _, _ = _load(tmp_path, _cross_axis(), "coupled")
    fluid = rt.hydrodynamics.full_matrix_hydrodynamics
    rng = np.random.default_rng(10271)
    for _ in range(8):
        dry = rng.normal(size=(6, 6))
        dry = dry.T @ dry + .02 * np.eye(6)
        factor = rng.normal(size=(6, 6))
        added = factor.T @ factor
        fluid.config = replace(fluid.config, added_mass_6x6=added)
        load = rng.normal(size=6)
        inverse = np.linalg.inv(dry)
        acceleration = np.linalg.solve(dry + added, load)
        actual = fluid.coupled_wrench_body(np.zeros(6), inverse @ load, inverse)
        np.testing.assert_allclose(actual, -added @ acceleration, atol=1.e-11, rtol=1.e-11)


def test_coupled_rejects_legacy_newton_before_backend_startup(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(PLANT))
    from physics.legacy import semi_implicit

    def started(*_):
        raise RuntimeError("legacy constructor called")

    monkeypatch.setattr(semi_implicit, "NewtonStep", started)
    with pytest.raises(ValueError, match="Coupled added mass requires CPU"):
        _load(tmp_path, _cross_axis(), "coupled", "newton")
    with pytest.raises(RuntimeError, match="legacy constructor called"):
        _load(tmp_path, np.zeros((6, 6)), "previous_step", "newton")


@pytest.mark.parametrize("engine,device", [
    ("newton-mujoco", "cuda"), ("mujoco", "other"), ("unknown", "cpu"),
])
def test_coupled_blocks_unsupported_solver_before_callbacks(engine, device, monkeypatch):
    from types import SimpleNamespace

    monkeypatch.syspath_prepend(str(PLANT))
    from sim.runtime.runner_step_setup import create_runner_step_setup

    physics = SimpleNamespace(underwater_wrench_runtime=SimpleNamespace(coupled_inertia=object()))
    with pytest.raises(ValueError, match="Coupled added mass requires CPU"):
        create_runner_step_setup(
            args=SimpleNamespace(engine=engine, device=device), mujoco_module=None,
            initial_setup=None, control_setup=None,
            physics_setup=SimpleNamespace(physics=physics, model_io=None),
            plant_replay_direct_rcout=True,
        )
