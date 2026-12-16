"""Exercise the opt-in simulator schedule without a live controller."""
import pytest
from uuv_mujoco.sim.scheduling import Calendar, Task, compile_cycle


def test_calendar_and_rewind():
    table = Calendar()
    assert len(table.slots) == 20
    assert [i for i, mask in enumerate(table.slots) if mask & table.FCU] == [0, 5, 10, 15]
    assert table.slot(.0005) == 3
    assert table.slot(.0005) == 0
    assert table.slot(.001) == 0
    assert table.slot(0) == 3
    assert table.epoch == 1
    with pytest.raises(ValueError):
        table.slot(.002)


def test_fractional_registration_and_bad_graph():
    plan = compile_cycle([Task("camera",30,("physics",)), Task("physics",2000)], 2000)
    assert len(plan) == 200
    assert [i for i, row in enumerate(plan) if "camera" in row] == [0,67,134]
    assert plan[0] == ("physics", "camera")
    for bad in ([Task("a",1,("b",))], [Task("a",1,("a",))],
                [Task("a",100,("b",)), Task("b",30)], [Task("a",1)]*2,
                [Task("a",0)], [Task("a",3000)]):
        with pytest.raises(ValueError):
            compile_cycle(bad, 2000)


def test_carry_over_and_rebase_are_visible(tmp_path):
    from tools.schedule_report import summarize
    from uuv_mujoco.sim.scheduling.trace import Journal
    p = tmp_path / "jobs.bin"
    with Journal(p, .0005) as t:
        for slot, ready, start, end in [(0,1.,1.,1.0008),(1,1.0005,1.0008,1.0011),
                                         (2,1.0018,1.0018,1.0019)]:
            t.begin(ready)
            t.end(start,end)
    r = summarize(p)
    assert (r["ticks"],r["over"],r["late"],r["rebased"]) == (3,1,3,1)
    assert r["inherited"] == 1
    assert r["residual_start_p50_p99_us"] == pytest.approx([0., 0.])
    with pytest.raises(FileExistsError):
        Journal(p,.0005)
    p.write_bytes(p.read_bytes()[:-1])
    with pytest.raises(ValueError):
        summarize(p)


def test_acceleration_is_identical_and_cannot_alias_plant_memory():
    from types import SimpleNamespace
    import numpy as np
    from bridge.ros2_sitl_sensor_vectors import _scheduled_accel
    from bridge.ros2_sitl_sensor_imu_state import scaled_accel
    from bridge.ros2_state_specific_force import clipped_specific_force, apply_sitl_accel_sign_contract

    owner = SimpleNamespace(_sitl_accel_xy_sign=-1., _sitl_accel_z_sign=1.,
                            _imu_acc_clip_mps2=15., _imu_accel_xy_scale=.95, _imu_accel_z_scale=1.02)
    for v in ([1., -3., 21.], [float("nan"), -float("inf"), float("inf")], [-0., 0., -15.]):
        force = np.array(v)
        expected = scaled_accel(owner, clipped_specific_force(owner, apply_sitl_accel_sign_contract(owner, force)))
        actual = _scheduled_accel(owner, force)
        assert actual.tobytes() == expected.tobytes()
        assert not np.shares_memory(actual, force)
        np.testing.assert_array_equal(force, v)


def test_trace_partial_block_and_full_block(monkeypatch, tmp_path):
    from sim.runtime.headless_loop_runtime import run_headless_loop
    from tools.schedule_report import summarize
    from types import SimpleNamespace

    path = tmp_path / "loop.jobs"
    monkeypatch.setenv("UUV_SCHEDULE_TRACE", str(path))
    monkeypatch.delenv("UUV_STEP_TRACE", raising=False)
    run_headless_loop(stop_event=SimpleNamespace(is_set=lambda: False), max_steps=513,
                      viewer_controls=SimpleNamespace(enable_pause=False), timestep=.0005,
                      ros2_sensor_hz=100, run_step=lambda *args: None)
    assert summarize(path)["ticks"] == 513
    with pytest.raises(ValueError):
        summarize(path, seconds=100)


def test_registration_rejects_incompatible_rate_and_staged_observers():
    from sim.scheduling import attach
    from types import SimpleNamespace

    bridge = SimpleNamespace(native_sensors=SimpleNamespace(), sensor_dt=.01)
    args = SimpleNamespace(sitl=True, engine="newton-mujoco", zenoh=True,
                           profile="bluerov2_cad", thruster_loop_hz=100)
    model = SimpleNamespace(nu=6, opt=SimpleNamespace(timestep=.0005))
    with pytest.raises(ValueError):
        attach("static", args, model, bridge, False, 200)
    attach("static", args, model, bridge, False, 400)
    assert not bridge.native_sensors._schedule_ping
    attach("split", args, model, bridge, False, 400)
    assert bridge.native_sensors._schedule_ping
    bridge.native_sensors._stage_native = True
    with pytest.raises(ValueError):
        attach("static", args, model, bridge, False, 400)
    with pytest.raises(ValueError):
        Calendar("unknown")


def test_screen_requires_matching_runs_and_original_deadlines():
    from tools.schedule_screen import screen

    cpu = dict(base="a", schedule="static", workload="station", seconds=60,
               device="cpu", functional=True, hz=2000, rtf=1, over_pct=.8,
               p99_ms=.48, original_late_pct=.95)
    cuda = dict(cpu, device="cuda", original_late_pct=1.)
    assert screen([cpu])["status"] == "unverified"
    assert screen([cpu, cuda])["repeat"] == "cpu"
    for fail in (dict(functional=False), dict(p99_ms=.51), dict(over_pct=1), dict(hz=1999)):
        assert screen([cpu, dict(cpu, **fail), cuda])["status"] == "no_candidate"
    with pytest.raises(ValueError):
        screen([cpu, dict(cuda, schedule="legacy")])


def test_shadow_rejects_a_missed_release():
    schedule = Calendar("shadow")
    with pytest.raises(RuntimeError, match="mismatch"):
        schedule.check(schedule.FCU, schedule.slot(0.), False)


def test_journal_preserves_completed_work_on_error_and_skips_incomplete_step(tmp_path):
    from types import SimpleNamespace
    from tools.schedule_report import summarize
    from uuv_mujoco.sim.scheduling.trace import Journal

    driver = SimpleNamespace(sync_s=.1)
    bridge = SimpleNamespace()
    runtime = SimpleNamespace(mujoco=driver, get_ros_bridge=lambda: bridge)
    path = tmp_path / "timing.jobs"
    with pytest.raises(RuntimeError):
        with Journal(path, .0005, runtime) as journal:
            assert bridge.job_trace is driver.job_trace is runtime.job_trace is journal
            journal.begin(1.)
            journal.mask |= journal.FCU
            driver.sync_s += .00021
            journal.end(1., 1.0003)
            journal.begin(1.0005)
            raise RuntimeError("aborted step")
    assert bridge.job_trace is driver.job_trace is runtime.job_trace is None
    stats = summarize(path)
    assert stats["ticks"] == stats["jobs"]["fcu"]["ticks"] == 1
    assert stats["phases"]["sync"]["p50_p99_us"] == pytest.approx([210., 210.])


@pytest.mark.parametrize("offset", [0., 1.])
def test_phased_slots_preserve_fcu_and_observation_epochs(offset):
    plan = Calendar("phased")
    for i in range(40):
        stamp = offset + i * .0005
        bits = plan.slot(stamp)
        assert bool(bits & plan.FCU) == (i % 5 == 0)
        assert bool(bits & plan.GENERAL) == (i % 20 == 0)
        assert bool(bits & plan.ACOUSTIC) == (i % 20 == 1)
        assert bool(bits & plan.MODEL) == (i % 20 == 2)
        assert bool(bits & plan.DELIVER) == (i % 20 == 3)
        assert plan.slot(stamp) == 0
    assert plan.slot(0.) == plan.FCU | plan.GENERAL


def test_phased_rejects_cuda_and_staging():
    from types import SimpleNamespace
    from sim.scheduling import attach

    args = SimpleNamespace(sitl=True, engine="newton-mujoco", zenoh=True, device="cuda",
                           profile="bluerov2_cad", thruster_loop_hz=100)
    model = SimpleNamespace(nu=6, opt=SimpleNamespace(timestep=.0005))
    bridge = SimpleNamespace(native_sensors=SimpleNamespace(), sensor_dt=.01)
    with pytest.raises(ValueError, match="CPU"):
        attach("phased", args, model, bridge, False, 400)
    args.device = "cpu"
    bridge.native_sensors._stage_native = True
    with pytest.raises(ValueError, match="unstaged"):
        attach("phased", args, model, bridge, False, 400)
