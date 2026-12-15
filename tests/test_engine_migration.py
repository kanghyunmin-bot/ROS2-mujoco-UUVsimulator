"""Engine dispatch, converted geometry and wall-clock reporting contracts."""

from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest

from physics.engines import DEFAULT_ENGINE, select_engine
from tools.step_report import summarize


SCENES = Path(__file__).resolve().parents[1] / "uuv_mujoco/scenes"


def test_default_pool_and_legacy_routes():
    args = dict(vehicle="bluerov2_standard", engine=None, ros2=False, fluid_model="legacy",
                scene=SCENES / "bluerov2_research_pool_scene.xml")
    base = SimpleNamespace(**args)
    assert select_engine(base) == DEFAULT_ENGINE == "newton-mujoco"
    assert select_engine(base, replay=True) == "mujoco"
    for override in (dict(ros2=True), dict(fluid_model="current"), dict(vehicle="custom"),
                     dict(scene=SCENES / "bluerov2_dfki_scene.xml"), dict(engine="mujoco")):
        assert select_engine(SimpleNamespace(**(args | override))) == "mujoco"
    for engine in ("newton", "newton-mujoco"):
        assert select_engine(SimpleNamespace(**(args | dict(engine=engine)))) == engine
    from physics.newton_step import NewtonStep
    from physics.legacy.semi_implicit import NewtonStep as Legacy
    assert NewtonStep is Legacy


def test_default_steps_once_and_no_mjcf_sensor_fallback(simulator):
    from physics.newton_mujoco_step import NewtonMuJoCoStep
    run = simulator()
    solver = run.steps.step_runtime.mujoco
    assert isinstance(solver, NewtonMuJoCoStep)
    assert run.model.nsensor == solver.solver.mj_model.nsensor == 0
    assert not run.model.opt.density and not run.model.opt.viscosity
    assert not solver.solver.mj_model.opt.density and not solver.solver.mj_model.opt.viscosity
    run.steps.run_step(True, publish_ros=False)
    assert run.data.time == 0
    run.steps.run_step(False, publish_ros=False)
    assert run.data.time == pytest.approx(.0005)
    assert solver.solver.mj_data.time == pytest.approx(run.data.time)


def test_dfki_plane_contact_and_guard_against_wrong_floor():
    from physics.newton_mujoco_step import NewtonMuJoCoStep, _validate_import
    path = SCENES / "bluerov2_dfki_scene.xml"
    model = mj.MjModel.from_xml_path(str(path))
    model.opt.density = model.opt.viscosity = 0.
    model.opt.timestep = .001
    engine = NewtonMuJoCoStep(mj, model, path)
    data, ref = mj.MjData(model), mj.MjData(model)
    for state in (ref, data):
        state.qpos[2] = float(np.float32(-7.91))
        mj.mj_forward(model, state)
    mj.mj_step(model, ref)
    engine.mj_step(model, data)
    assert data.ncon and engine.solver.mj_data.ncon
    np.testing.assert_allclose(data.qvel, ref.qvel, atol=2e-5)
    engine.solver.mj_model.geom_pos[0, 2] += .05
    with pytest.raises(ValueError, match="geom_pos"):
        _validate_import(mj, model, engine.solver.mj_model)


def test_solver_warning_stops_before_next_command(tmp_path, monkeypatch):
    from sim.runtime import physics_step_guard as guard
    monkeypatch.setattr(guard, "__file__", str(tmp_path/"a/b/guard.py"))
    model = mj.MjModel.from_xml_string("<mujoco><worldbody/></mujoco>")
    data, other = mj.MjData(model), mj.MjData(model)

    def advance(model, data):
        data.time += model.opt.timestep
        other.warning[mj.mjtWarning.mjWARN_BADQACC].number += 1

    adapter = SimpleNamespace(mjtWarning=mj.mjtWarning, warning_data=other, mj_step=advance)
    with pytest.raises(RuntimeError, match="Physics instability"):
        guard.step_with_reset_guard(adapter, model, data)
    assert len(list(tmp_path.rglob("*.npz"))) == 1


def test_step_timing_distinguishes_latency_and_throughput(tmp_path):
    from sim.runtime.step_trace import StepTrace
    path = tmp_path / "trace"
    trace = StepTrace(path, .0005)
    for i in range(1024):
        start = i * .0005
        trace.record(start, start, start + .00025)
    report = summarize(path, 0, .5)
    assert report["hz"] == 2000
    assert report["compute_ms"]["p99"] == pytest.approx(.25)
    assert report["late_finishes"] == report["compute_over_budget"] == 0
    with pytest.raises(ValueError, match="more seconds"):
        summarize(path, 0, 1.)
    with pytest.raises(FileExistsError):
        StepTrace(path, .0005)


@pytest.mark.parametrize("field", ["qpos", "qvel", "qacc", "time"])
def test_small_vector_guard_saves_the_finite_state_before_failure(tmp_path, monkeypatch, field):
    from sim.runtime import physics_step_guard as guard
    monkeypatch.setattr(guard, "__file__", str(tmp_path/"a/b/guard.py"))
    model = mj.MjModel.from_xml_path(str(SCENES / "bluerov2_research_pool_scene.xml"))
    data = mj.MjData(model)
    data.qvel[2] = .2
    data.ctrl[:] = .1
    previous = {key: getattr(data, key).copy() for key in (
        "qpos", "qvel", "qacc", "qacc_warmstart", "ctrl", "eq_active", "xfrc_applied", "qfrc_applied",
    )}

    def advance(model, data):
        data.time += model.opt.timestep
        data.ctrl[:] = 0.
        if field == "time":
            data.time = np.inf
        else:
            getattr(data, field)[-1] = np.nan

    adapter = SimpleNamespace(mjtWarning=mj.mjtWarning, mj_step=advance)
    with pytest.raises(RuntimeError, match="Physics instability"):
        guard.step_with_reset_guard(adapter, model, data)
    with np.load(next(tmp_path.rglob("*.npz"))) as saved:
        for key, value in previous.items():
            np.testing.assert_array_equal(saved[key], value)
