"""Managed device forwarding and verification without firmware or CUDA execution."""
from types import SimpleNamespace

import pytest

from tools.check_station import _check_device, _check_physics_ready
from uuv_mujoco import pilot
from uuv_mujoco.pilot import Options
from uuv_mujoco.sitl import _session_options


@pytest.mark.parametrize("device,requested,expected", [("cpu", None, False), ("cpu", False, False),
                                                       ("cuda", None, True), ("cuda", True, True),
                                                       ("cuda", False, False)])
def test_managed_device_options_keep_forwarded_flags(device, requested, expected):
    arguments = ["--engine", "newton-mujoco", "--device", device]
    if requested is not None:
        arguments.append("--cuda-graph" if requested else "--no-cuda-graph")
    selected, forwarded = _session_options(arguments, False)
    assert selected.device == device and selected.cuda_graph is expected
    assert forwarded == arguments


@pytest.mark.parametrize("arguments", [["--engine", "mujoco", "--device", "cuda"],
                                        ["--engine", "newton", "--device", "cuda"],
                                        ["--device", "cpu", "--cuda-graph"]])
def test_incompatible_managed_device_fails_before_startup(arguments):
    with pytest.raises(ValueError):
        _session_options(arguments, False)


@pytest.mark.parametrize("device,requested,flag", [("cpu", None, "--no-cuda-graph"),
                                                   ("cuda", None, "--cuda-graph"),
                                                   ("cuda", False, "--no-cuda-graph")])
def test_bench_forwards_resolved_device_to_real_runner(monkeypatch, device, requested, flag):
    captured = {}

    class ReachedSimulation(Exception):
        pass

    def simulation(*args, **kwargs):
        captured.update(kwargs)
        raise ReachedSimulation

    monkeypatch.setenv("ARDUPILOT_ROOT", "/unused/local/sitl")
    monkeypatch.setattr(pilot, "simulation", simulation)
    with pytest.raises(ReachedSimulation):
        with pilot.bench(Options(device=device, cuda_graph=requested)):
            pytest.fail("No process should have been started")
    forwarded = captured["sim_args"]
    assert forwarded[forwarded.index("--device") + 1] == device
    assert flag in forwarded
    assert ("--no-cuda-graph" if flag == "--cuda-graph" else "--cuda-graph") not in forwarded


def test_station_requires_cuda_metadata_and_matches_graph():
    args = SimpleNamespace(engine="newton-mujoco", device="cuda", cuda_graph=False)
    _check_device(dict(device="cuda", cuda_graph=False), args)
    for packet in ({}, dict(device="cpu", cuda_graph=False), dict(device="cuda", cuda_graph=True),
                   dict(device="cuda", cuda_graph=0)):
        with pytest.raises(RuntimeError):
            _check_device(packet, args)
    _check_device({}, SimpleNamespace(engine="mujoco"))


def test_readiness_uses_real_cuda_marker_and_graph():
    _check_physics_ready("[physics] engine=mujoco mujoco=4.1.0", "mujoco", "cpu", False)
    _check_physics_ready("[physics] CUDA ready device=cuda:0 graph=0", "newton-mujoco", "cuda", False)
    for text in ("[physics] engine=newton-mujoco mujoco=4.1.0", "[physics] CUDA ready device=cuda:0 graph=1", "[physics] CUDA ready device=cuda:0 graph=01"):
        with pytest.raises(RuntimeError, match="readiness"):
            _check_physics_ready(text, "newton-mujoco", "cuda", False)


@pytest.mark.parametrize("device,engine,timeout", [
    ("cpu", "mujoco", None), ("cpu", "newton-mujoco", 60.), ("cuda", "newton-mujoco", 60.),
])
def test_newton_solver_allows_cold_firmware_startup(tmp_path, monkeypatch, device, engine, timeout):
    from unittest.mock import Mock
    from uuv_mujoco import sitl

    for name in ("build/sitl/bin/ardusub", "Tools/autotest/default_params/sub.parm"):
        target = tmp_path / name
        target.parent.mkdir(parents=True)
        target.touch()
    monkeypatch.setattr(sitl, "ROOT", tmp_path)
    monkeypatch.setattr(sitl, "find_spec", lambda _: True)
    monkeypatch.setattr(sitl, "_ports", Mock())
    monkeypatch.setattr(sitl.subprocess, "Popen", Mock(side_effect=[Mock(), Mock()]))
    monkeypatch.setattr(sitl, "_stop", Mock())
    connect = Mock(side_effect=TimeoutError)
    monkeypatch.setattr(sitl, "connect_ardusub", connect)
    with pytest.raises(TimeoutError):
        with sitl.simulation(tmp_path, sim_args=["--engine", engine, "--device", device]):
            pytest.fail("Connection must fail in this fixture")
    if timeout is None:
        connect.assert_called_once_with(14540)
    else:
        connect.assert_called_once_with(14540, timeout=timeout)
