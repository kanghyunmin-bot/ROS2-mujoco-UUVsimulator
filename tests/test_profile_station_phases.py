"""Checks for the opt-in station diagnostic without a simulator or SITL."""

import json
from pathlib import Path
import subprocess
import sys

from tools.profile_station_phases import PhaseProfiler, percentile


def test_percentile_and_bounded_sample_report():
    profiler = PhaseProfiler(max_samples=2)
    profiler._record("example", 1_000_000, 500_000)
    profiler._record("example", 3_000_000, 2_000_000)
    profiler._record("example", 9_000_000, 4_000_000)
    report = profiler.report()["phases"]["example"]
    assert report["count"] == 3
    assert report["recorded"] == 2
    assert report["truncated"] is True
    assert report["wall_ms"]["p50"] == 2
    assert report["wall_ms"]["max"] == 9
    assert report["wall_minus_cpu_ms"]["p50"] == .75
    assert percentile([], .99) is None


def test_profile_records_inclusive_nested_calls_without_changing_result():
    file_name = Path(__file__).name
    profiler = PhaseProfiler(phases={(file_name, "outer"): "outer", (file_name, "inner"): "inner"})

    def inner(value):
        return value * 2

    def outer(value):
        return inner(value) + 1

    old = sys.getprofile()
    try:
        sys.setprofile(profiler)
        assert outer(3) == 7
    finally:
        sys.setprofile(old)
    phases = profiler.report()["phases"]
    assert phases["outer"]["count"] == phases["inner"]["count"] == 1
    assert phases["outer"]["wall_ms"]["max"] >= phases["inner"]["wall_ms"]["max"]


def test_solver_subtraction_through_wrapper():
    profiler = PhaseProfiler()
    namespace = {}
    exec(compile("def step():\n    import time\n    time.sleep(0.01)\n", "solver_mujoco.py", "exec"), namespace)
    solver_step = namespace["step"]

    def wrapper():
        solver_step()

    namespace = {"wrapper": wrapper}
    exec(compile("def mj_step():\n    wrapper()\n", "newton_mujoco_step.py", "exec"), namespace)
    old = sys.getprofile()
    try:
        sys.setprofile(profiler)
        namespace["mj_step"]()
    finally:
        sys.setprofile(old)
    phases = profiler.report()["phases"]
    assert phases["newton_solver"]["count"] == 1
    assert phases["newton_adapter_excluding_solver"]["wall_ms"]["max"] < phases["newton_solver"]["wall_ms"]["max"]


def test_launcher_profiles_only_named_simulator_child(tmp_path):
    root = Path(__file__).resolve().parents[1]
    fake = tmp_path / "run_uuv_mujoco.py"
    fake.write_text("print('fake simulator')\n", encoding="utf-8")
    output = tmp_path / "profile.json"
    cmd = [sys.executable, str(root / "tools/profile_station_phases.py"), "--output", str(output),
           "--", sys.executable, str(fake)]
    result = subprocess.run(cmd, capture_output=True, text=True, cwd=root, timeout=30)
    assert result.returncode == 0, result.stderr
    data = json.loads(output.read_text(encoding="utf-8"))
    assert data["diagnostic_only"] is True
    assert data["argv"][0] == str(fake)
    result = subprocess.run(cmd, capture_output=True, text=True, cwd=root, timeout=30)
    assert result.returncode != 0
    assert "output already exists" in result.stderr


def test_unrelated_python_process_is_not_profiled(tmp_path):
    root = Path(__file__).resolve().parents[1]
    other = tmp_path / "other.py"
    other.write_text("pass\n", encoding="utf-8")
    output = tmp_path / "profile.json"
    result = subprocess.run([sys.executable, str(root / "tools/profile_station_phases.py"), "--output", str(output),
                             "--", sys.executable, str(other)], capture_output=True, text=True, cwd=root, timeout=30)
    assert result.returncode == 0
    assert not output.exists()
    assert "No profile was written" in result.stderr


def test_launcher_starts_at_first_tick(tmp_path):
    root = Path(__file__).resolve().parents[1]
    runtime = tmp_path / "sim/runtime"
    runtime.mkdir(parents=True)
    (tmp_path / "sim/__init__.py").write_text("", encoding="utf-8")
    (runtime / "__init__.py").write_text("", encoding="utf-8")
    (runtime / "simulation_step_runtime.py").write_text(
        "class SimulationStepRuntime:\n    def run_step(self):\n        return 42\n", encoding="utf-8")
    fake = tmp_path / "run_uuv_mujoco.py"
    fake.write_text("from sim.runtime.simulation_step_runtime import SimulationStepRuntime\n"
                    "step = SimulationStepRuntime().run_step\nfor _ in range(3): assert step() == 42\n", encoding="utf-8")
    output = tmp_path / "profile.json"
    result = subprocess.run([sys.executable, str(root / "tools/profile_station_phases.py"), "--output", str(output),
                             "--ticks", "1", "--", sys.executable, str(fake)], capture_output=True, text=True, cwd=root, timeout=30)
    assert result.returncode == 0, result.stderr
    data = json.loads(output.read_text(encoding="utf-8"))
    assert data["profiling_started_unix_s"] is not None
    assert data["phases"]["physics_tick"]["count"] == 1
