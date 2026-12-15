"""Newton's cached CPU state conversion must match the upstream implementation."""
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from physics.newton_mujoco_step import NewtonMuJoCoStep


@pytest.fixture
def cached_and_upstream(tmp_path):
    pytest.importorskip("newton")
    scene = tmp_path / "contact.xml"
    scene.write_text('''<mujoco>
      <option timestep=".001" integrator="implicit"/>
      <worldbody>
        <geom name="floor" type="plane" size="4 4 .1"/>
        <body name="synthetic_hull" pos="0 0 .4">
          <freejoint/>
          <inertial pos=".1 .02 -.03" mass="5" diaginertia="1 1.2 1.4"/>
          <geom type="sphere" size=".2"/>
          <site name="port" pos="0 .3 0"/>
          <site name="starboard" pos="0 -.3 0"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="port_motor" site="port" gear="1 0 0 0 0 0"/>
        <motor name="starboard_motor" site="starboard" gear="1 0 0 0 0 0"/>
      </actuator>
    </mujoco>''')
    model = mj.MjModel.from_xml_path(str(scene))
    cached = NewtonMuJoCoStep(mj, model, scene)
    reference = NewtonMuJoCoStep(mj, model, scene)
    assert cached.solver._state_cache is not None, "Expected the supported cache path"
    reference.solver._state_cache = None
    reference.solver._direct = None
    return model, cached, reference


def assert_same_state(cached, reference):
    for state_name in ("src", "dst"):
        a, b = getattr(cached, state_name), getattr(reference, state_name)
        for field in ("joint_q", "joint_qd", "body_q", "body_qd"):
            np.testing.assert_array_equal(getattr(a, field).numpy(), getattr(b, field).numpy())
    for field in ("qpos", "qvel", "qacc", "ctrl", "xfrc_applied", "qfrc_applied"):
        np.testing.assert_array_equal(getattr(cached.solver.mj_data, field), getattr(reference.solver.mj_data, field))
    assert cached.solver.mj_data.time == reference.solver.mj_data.time


def exercise(model, cached, reference, *, root_xyz, floor_z=None):
    actual, expected = mj.MjData(model), mj.MjData(model)
    rng = np.random.default_rng(1627)
    saw_contact = False
    for index in range(40):
        # Repeated externally imposed state exercises the hold and release shape.
        height = root_xyz[2] if floor_z is None or index % 2 == 0 else floor_z
        quat = rng.normal(size=4)
        quat /= np.linalg.norm(quat)
        actual.qpos[:7] = [root_xyz[0], root_xyz[1], height, *quat]
        if model.nq > 7:
            actual.qpos[7:] = rng.uniform(-.2, .2, model.nq - 7)
        actual.qvel[:] = rng.uniform(-.5, .5, model.nv)
        if index in (6, 7, 8):
            actual.qpos[:7] = [*root_xyz, 1., 0., 0., 0.]
            actual.qvel[:] = 0.
        actual.ctrl[:] = rng.uniform(-2., 2., model.nu)
        actual.xfrc_applied[1:] = rng.uniform(-1., 1., (model.nbody - 1, 6))
        actual.time = index * model.opt.timestep
        mj.mj_forward(model, actual)
        saw_contact |= actual.ncon > 0
        mj.mj_copyData(expected, model, actual)
        cached.mj_step(model, actual)
        reference.mj_step(model, expected)
        for field in ("qpos", "qvel", "qacc", "ctrl", "xfrc_applied", "qfrc_applied"):
            np.testing.assert_array_equal(getattr(actual, field), getattr(expected, field))
        assert actual.time == expected.time
        assert actual.ncon == expected.ncon
        assert_same_state(cached, reference)
    return saw_contact


def test_cache_is_bitwise_equal_in_contact_and_rotating_flight(cached_and_upstream):
    model, cached, reference = cached_and_upstream
    assert exercise(model, cached, reference, root_xyz=[.2, -.1, .6], floor_z=.15)


def test_default_scene_is_bitwise_equal(simulator):
    sim = simulator("--engine", "newton-mujoco", "--profile", "bluerov2_cfd")
    cached = sim.steps.step_runtime.mujoco
    scene = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    reference = NewtonMuJoCoStep(mj, sim.model, scene)
    assert cached.solver._state_cache is not None
    reference.solver._state_cache = None
    reference.solver._direct = None
    exercise(sim.model, cached, reference, root_xyz=[-3.25, 0., -2.])


def test_nonbound_and_unsupported_calls_fall_back(cached_and_upstream, monkeypatch):
    import warp as wp
    from newton.solvers import SolverMuJoCo

    model, engine, _ = cached_and_upstream
    solver = engine.solver
    calls = []
    def push(*args, **kwargs):
        calls.append("push")
        return "upstream-push"
    def pull(*args, **kwargs):
        calls.append("pull")
        return "upstream-pull"
    monkeypatch.setattr(SolverMuJoCo, "_update_mjc_data", push)
    monkeypatch.setattr(SolverMuJoCo, "_update_newton_state", pull)
    other = solver.model.state()
    assert solver._update_mjc_data(solver.mj_data, solver.model, other) == "upstream-push"
    assert solver._update_mjc_data(solver.mj_data, solver.model, engine.src, None, False) == "upstream-push"
    mask = wp.ones(1, dtype=wp.bool, device="cpu")
    assert solver._update_mjc_data(solver.mj_data, solver.model, engine.src, mask) == "upstream-push"
    assert solver._update_newton_state(solver.model, other, solver.mj_data, engine.src) == "upstream-pull"
    assert solver._update_newton_state(solver.model, engine.dst, solver.mj_data, engine.src, object()) == "upstream-pull"
    engine.ctrl.joint_f.numpy()[0] = 1.
    assert solver._update_mjc_data(solver.mj_data, solver.model, engine.src) == "upstream-push"
    assert calls == ["push", "push", "push", "pull", "pull", "push"]


def test_cache_rejects_pointer_changes_particle_inputs_and_active_tape(cached_and_upstream, monkeypatch):
    import warp as wp
    from newton.solvers import SolverMuJoCo

    _, engine, _ = cached_and_upstream
    solver = engine.solver
    calls = []
    def push(*args, **kwargs):
        calls.append("fallback")
    monkeypatch.setattr(SolverMuJoCo, "_update_mjc_data", push)
    model = solver.model
    original_axis = model.joint_axis
    model.joint_axis = wp.clone(original_axis)
    try:
        solver._update_mjc_data(solver.mj_data, model, engine.src)
    finally:
        model.joint_axis = original_axis
    original_particles = solver._particle_qpos_adr
    solver._particle_qpos_adr = wp.zeros(1, dtype=int, device="cpu")
    try:
        solver._update_mjc_data(solver.mj_data, model, engine.src)
    finally:
        solver._particle_qpos_adr = original_particles
    with wp.Tape():
        solver._update_mjc_data(solver.mj_data, model, engine.src)
    assert calls == ["fallback"] * 3


def test_recorded_fk_rejects_changed_articulation_inputs(cached_and_upstream, monkeypatch):
    import warp as wp
    from newton.solvers import SolverMuJoCo

    _, engine, _ = cached_and_upstream
    solver = engine.solver
    model = solver.model
    calls = []
    monkeypatch.setattr(SolverMuJoCo, "_update_newton_state", lambda *args, **kwargs: calls.append("fallback"))
    for name in ("articulation_start", "articulation_end", "_fk_joint_order", "joint_articulation", "joint_parent"):
        original = getattr(model, name)
        setattr(model, name, wp.clone(original) if original is not None else wp.zeros(1, dtype=int, device="cpu"))
        try:
            solver._update_newton_state(model, engine.dst, solver.mj_data, engine.src)
        finally:
            setattr(model, name, original)
    for name in ("articulation_count", "max_joints_per_articulation"):
        original = getattr(model, name)
        setattr(model, name, original + 1)
        try:
            solver._update_newton_state(model, engine.dst, solver.mj_data, engine.src)
        finally:
            setattr(model, name, original)
    assert calls == ["fallback"] * 7
