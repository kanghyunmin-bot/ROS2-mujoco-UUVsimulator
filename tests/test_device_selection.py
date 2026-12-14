"""CPU stays opt-in dependency free and incompatible CUDA combinations fail closed."""

from types import SimpleNamespace

import pytest

from physics.engines import _use_cuda_graph, select_engine


def test_device_and_graph_selection():
    assert _use_cuda_graph("newton-mujoco", "cuda", None)
    assert not _use_cuda_graph("newton-mujoco", "cuda", False)
    assert not _use_cuda_graph("newton-mujoco", "cpu", None)
    for engine in ("mujoco", "newton"):
        with pytest.raises(ValueError, match="newton-mujoco"):
            _use_cuda_graph(engine, "cuda", False)
    with pytest.raises(ValueError, match="cuda"):
        _use_cuda_graph("mujoco", "cpu", True)
    with pytest.raises(ValueError, match="device"):
        _use_cuda_graph("newton-mujoco", "gpu", None)
    assert select_engine(SimpleNamespace(engine=None, device="cuda"), replay=True) == "newton-mujoco"


def test_unavailable_cuda_cannot_fall_back_to_cpu():
    from physics.newton_cuda_step import _cuda_device
    with pytest.raises(RuntimeError, match="CUDA"):
        _cuda_device("cpu")


def test_resident_graph_matches_uncaptured_and_preserves_dynamic_updates(simulator):
    import numpy as np
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    pytest.importorskip("newton")
    endpoints = []
    for flag in ("--no-cuda-graph", "--cuda-graph"):
        sim = simulator("--engine", "newton-mujoco", "--device", "cuda", flag,
                        "--profile", "bluerov2_cfd")
        engine = sim.steps.step_runtime.mujoco
        p = engine.plant
        assert p.state.body_q.device.is_cuda and p.data.qpos.device.is_cuda
        d = sim.data
        start = d.time
        responses = []
        for tick in range(12):
            for name in engine.names:
                engine.actuator.target[name] = .55 if tick < 4 else -.6
            due = tick % 2 == 0
            engine.prepare(d, due, .02)
            engine.mj_step(sim.model, d)
            responses.append(d.ctrl.copy())
            assert d.time == pytest.approx(start + (tick+1)*sim.model.opt.timestep)
            assert p.view[44] == tick+1
            assert p.current == (tick+1) % 2
        assert len(p.graphs) == (2 if engine.graph else 0)
        assert np.max(np.abs(responses[0])) > 0
        np.testing.assert_array_equal(responses[::2], responses[1::2])
        assert np.min(responses[-1]) < 0
        endpoints.append(np.r_[d.qpos[:7], d.qvel[:6], np.ravel(responses)])
    np.testing.assert_allclose(*endpoints, rtol=1.e-5, atol=1.e-6)
