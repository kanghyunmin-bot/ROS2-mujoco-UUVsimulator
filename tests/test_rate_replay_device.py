"""Device routing contracts for offline DFKI replay without starting simulation."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


spec = importlib.util.spec_from_file_location(
    "rate_replay_device", Path(__file__).resolve().parents[1] / "tools/rate_replay.py")
rate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rate)


def test_defaults_and_explicit_cuda_modes():
    assert rate.replay_modes("cpu", None, None, None) == (("mujoco", "newton-mujoco"), (500, 1000, 2000), False)
    assert rate.replay_modes("cuda", None, None, [2000]) == (("newton-mujoco",), (2000,), True)
    assert rate.replay_modes("cuda", "newton-mujoco", False, [500, 2000]) == (
        ("newton-mujoco",), (500, 2000), False)
    assert rate.replay_modes("cpu", "newton-mujoco", False, [2000]) == (("newton-mujoco",), (2000,), False)


@pytest.mark.parametrize("args", [
    ("cuda", "mujoco", None, None), ("cpu", "mujoco", True, None),
    ("other", None, None, None), ("cpu", "newton", None, None),
    ("cpu", None, None, [500, 500]), ("cpu", None, None, [400]),
])
def test_invalid_modes_fail_before_replay(args):
    with pytest.raises(ValueError):
        rate.replay_modes(*args)


def _driver(device="cuda:0", graph=True, native=False):
    class Device:
        is_cuda = not native
        name = "Example GPU"

        def __str__(self):
            return device

    actual = Device()
    plant = SimpleNamespace(device=actual, solver=SimpleNamespace(use_mujoco_cpu=False),
                            data=SimpleNamespace(qpos=SimpleNamespace(device=actual)),
                            graphs={0: object()} if graph else {}, steps=0)
    return SimpleNamespace(resident_cuda=True, graph=graph, plant=plant)


def test_actual_device_graph_and_solver_are_checked():
    driver = _driver()
    steps = SimpleNamespace(step_runtime=SimpleNamespace(mujoco=driver))
    observed = rate.actual_execution(steps, "cuda", True)
    assert observed["actual_device"] == "cuda:0"
    assert observed["actual_cuda_graph"] is True
    with pytest.raises(ValueError, match="driver"):
        rate.actual_execution(steps, "cpu", False)
    with pytest.raises(ValueError, match="graph"):
        rate.actual_execution(steps, "cuda", False)
    driver.plant.solver.use_mujoco_cpu = True
    with pytest.raises(ValueError, match="solver"):
        rate.actual_execution(steps, "cuda", True)


@pytest.mark.parametrize("device,graph", [("cpu", False), ("cuda", True), ("cuda", False)])
def test_run_window_passes_device_preserving_pwm_layout(monkeypatch, tmp_path, device, graph):
    initial = SimpleNamespace(model=SimpleNamespace(opt=SimpleNamespace(timestep=.0005)),
                              data=SimpleNamespace(time=0.))
    driver = _driver(graph=graph) if device == "cuda" else SimpleNamespace(solver=object())
    def advance(*args, **kwargs):
        initial.data.time += initial.model.opt.timestep
        if device == "cuda":
            driver.plant.steps += 1
    steps = SimpleNamespace(step_runtime=SimpleNamespace(mujoco=driver), run_step=advance)
    seen = {}
    def original(args):
        seen.update(device=args.device, graph=args.cuda_graph, pwm_layout=args.pwm_layout)
        return [None, initial, None, None, steps, None]
    def replay(streams, start, folder, profile, engine):
        assert profile == "bluerov2_standard"
        runtime = rate.replay.create_runtime(SimpleNamespace(sitl=False, pwm_layout="dfki"))
        for _ in range(4):
            runtime[4].run_step(False, publish_ros=False)
        return {"start_s": start}
    monkeypatch.setattr(rate.replay, "create_runtime", original)
    monkeypatch.setattr(rate.replay, "_replay", replay)
    monkeypatch.setattr(rate.np, "loadtxt", lambda *args, **kwargs: np.zeros((2, 2)))
    monkeypatch.setattr(rate.np, "savetxt", lambda *args, **kwargs: None)
    monkeypatch.setattr(rate.cal, "horizon_metrics", lambda *args: {})
    result = rate.run_window({}, 12., tmp_path, "newton-mujoco", 2000, .0005, device, graph)
    assert seen == {"device": device, "graph": graph, "pwm_layout": "dfki"}
    assert result["actual_device"] == ("cuda:0" if device == "cuda" else "cpu")
    assert result["actual_cuda_graph"] is graph
    assert result["reference_start_s"] == 12.
    assert result["actual_timestep_s"] == .0005
    assert result["warmup_steps"] == 1
    assert result["physics_steps"] == 4
