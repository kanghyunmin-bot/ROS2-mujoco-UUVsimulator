"""Check that a slow live clock cannot initiate a CUDA maneuver."""

import pytest


@pytest.mark.parametrize("ratio", [None, float("nan"), .1, .799])
def test_station_rejects_slow_or_unmeasured_cuda_clock(ratio):
    from uuv_mujoco.viser_app import _check_live_clock

    row = dict(device="cuda", enabled=True, armed=False, rtf=ratio, status="Ready")
    _check_live_clock(row)
    assert not row["enabled"] and "clock" in row["status"]


def test_station_keeps_stop_and_cpu_controls_available():
    from uuv_mujoco.viser_app import _check_live_clock

    for device, armed, ratio in (("cpu", False, .1), ("cuda", True, .1), ("cuda", False, .97)):
        row = dict(device=device, enabled=True, armed=armed, rtf=ratio, status="Ready")
        _check_live_clock(row)
        assert row["enabled"] and row["status"] == "Ready"


def test_single_live_upload_matches_three_device_views(simulator):
    import numpy as np
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    sim = simulator("--engine", "newton-mujoco", "--device", "cuda", "--cuda-graph",
                    "--profile", "bluerov2_cfd")
    engine = sim.steps.step_runtime.mujoco
    p = engine.plant
    for i, name in enumerate(engine.names):
        engine.actuator.target[name] = (i-2)*.1
    for tick in range(8):
        engine.prepare(sim.data, True, .01)
        assert p.targets.ptr == engine.device_inputs.ptr
        assert p.motor_dt.ptr == p.targets.ptr + 24
        assert p.motors.voltage.ptr == p.targets.ptr + 28
        np.testing.assert_array_equal(engine.device_inputs.numpy(), engine.host)
        engine.mj_step(sim.model, sim.data)
        assert p.motor_dt.numpy()[0] == -1
        assert p.steps == tick + 1
    assert engine.upload_bytes == 8 * 32


def test_previous_acoustic_work_fits_between_launch_and_readback(simulator, monkeypatch):
    """A pending observer sees only the last synchronized state, even on failure."""
    import numpy as np
    wp = pytest.importorskip("warp")
    if not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    sim = simulator("--engine", "newton-mujoco", "--device", "cuda", "--cuda-graph",
                    "--profile", "bluerov2_cad")
    engine = sim.steps.step_runtime.mujoco
    p = engine.plant
    calls = []
    sync = wp.synchronize_stream

    def synchronize(stream):
        sync(stream)
        calls.append(("sync", p.steps))

    monkeypatch.setattr(wp, "synchronize_stream", synchronize)
    for tick in range(5):
        engine.prepare(sim.data, tick == 0, .01)
        old_time, old_pose = sim.data.time, sim.data.qpos.copy()

        def observe():
            calls.append(("observe", p.steps))
            assert sim.data.time == old_time
            np.testing.assert_array_equal(sim.data.qpos, old_pose)
            if tick == 4:
                raise ValueError("observer failure")

        engine._during_integration = observe
        calls.clear()
        if tick == 4:
            with pytest.raises(ValueError, match="observer failure"):
                engine.mj_step(sim.model, sim.data)
        else:
            engine.mj_step(sim.model, sim.data)
            assert sim.data.time > old_time
        assert calls[-2:] == [("observe", tick + 1), ("sync", tick + 1)]
