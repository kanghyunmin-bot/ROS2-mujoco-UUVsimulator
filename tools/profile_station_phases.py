"""Profile selected functions in the simulator child of a managed station.

Usage: python tools/profile_station_phases.py --output /tmp/phases.json --
       .venv/bin/python -m uuv_mujoco.sitl --zenoh --profile bluerov2_cfd

The diagnostic installs a Python profiler only in a child whose script is named
run_uuv_mujoco.py. It adds substantial overhead and is not a benchmark.
"""

from __future__ import annotations

import argparse
import array
import atexit
import builtins
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time


# Values are inclusive and may overlap. Tuple keys use a source basename and
# Python function name so re-exported bridge functions are traced at definition.
PYTHON_PHASES = {
    ("simulation_step_runtime.py", "run_step"): "physics_tick",
    ("newton_mujoco_step.py", "mj_step"): "newton_adapter",
    ("solver_mujoco.py", "step"): "newton_solver",
    ("newton_mujoco_step.py", "_apply_mjc_control"): "newton_apply_control",
    ("solver_mujoco.py", "_apply_mjc_control"): "newton_apply_control",
    ("solver_mujoco.py", "_update_mjc_data"): "newton_to_mujoco_state",
    ("solver_mujoco.py", "_update_newton_state"): "mujoco_to_newton_state",
    ("context.py", "launch"): "warp_launch",
    ("thruster_actuator_forces.py", "update_thruster_forces"): "thruster_update",
    ("underwater_hydrostatic_runtime.py", "apply_hydrostatic_wrench"): "hydrostatics",
    ("underwater_hydrodynamics_custom.py", "apply_custom_hydrodynamics"): "hydrodynamics",
    ("ros2_sitl_sensor_vectors.py", "build_imu_dvl_state"): "imu_dvl_vectors",
    ("ros2_imu_bar30_sensor_runtime.py", "advance_imu_bar30_sensor_runtime"): "imu_bar30_advance",
    ("ros2_sitl_sensor_imu_state.py", "imu_body_vectors_from_snapshot"): "imu_vectors",
    ("ros2_sitl_sensor_dvl_state.py", "dvl_velocity_from_snapshot"): "dvl_velocity",
    ("ros2_dvl_beam_geometry.py", "dvl_beam_geometry_from_mujoco"): "dvl_beam_geometry",
    ("ros2_sitl_sensor_vertical.py", "build_bar30_vertical_state"): "bar30",
    ("ping360_sim_update.py", "update_ping360_simulator"): "ping360_update",
    ("ping360_profile.py", "scan_profile"): "ping360_scan",
    ("sitl_json_sender_io.py", "encode_sitl_json_payload"): "json_encode",
    ("sitl_json_sender_io.py", "send_sitl_json_bytes"): "json_send",
    ("sitl_json_servo_endpoint.py", "_poll_servo_endpoint"): "servo_poll",
    ("zenoh_sensors.py", "publish"): "zenoh_publish",
    ("zenoh_sensors.py", "_send"): "zenoh_send",
    ("qgc_video_frame.py", "render_qgc_video_frame"): "render_frame",
    ("plant_link.py", "draw"): "plant_draw",
}


def percentile(values, fraction):
    """Return a linearly interpolated percentile in milliseconds."""
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    return (ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)) / 1e6


class PhaseProfiler:
    """Collect inclusive wall and thread CPU duration for selected calls."""

    def __init__(self, max_samples=250_000, phases=None):
        self.max_samples = max_samples
        self.phases = PYTHON_PHASES if phases is None else phases
        self.local = threading.local()
        self.samples = {}
        self.lock = threading.Lock()
        self.started = time.time()
        self.profiling_started = None

    def _state(self):
        if not hasattr(self.local, "active"):
            self.local.active = {}
            self.local.c_active = {}
        return self.local

    def _record(self, phase, wall, cpu):
        with self.lock:
            sample = self.samples.setdefault(phase, {"count": 0, "wall": array.array("Q"), "cpu": array.array("Q"),
                                                     "wall_max": 0, "cpu_max": 0, "gap_max": 0})
            wall, cpu = max(wall, 0), max(cpu, 0)
            sample["count"] += 1
            sample["wall_max"] = max(sample["wall_max"], wall)
            sample["cpu_max"] = max(sample["cpu_max"], cpu)
            sample["gap_max"] = max(sample["gap_max"], wall - cpu)
            if len(sample["wall"]) < self.max_samples:
                sample["wall"].append(wall)
                sample["cpu"].append(cpu)

    def __call__(self, frame, event, arg):
        state = self._state()
        if event == "call":
            key = (os.path.basename(frame.f_code.co_filename), frame.f_code.co_name)
            phase = self.phases.get(key)
            if phase:
                state.active[id(frame)] = (phase, time.perf_counter_ns(), time.thread_time_ns(), 0, 0)
        elif event == "return":
            value = state.active.pop(id(frame), None)
            if value is not None:
                phase, started, cpu_started, solver_wall, solver_cpu = value
                wall, cpu = time.perf_counter_ns() - started, time.thread_time_ns() - cpu_started
                self._record(phase, wall, cpu)
                if phase == "physics_tick" and getattr(self, "ticks", 0):
                    self.ticks -= 1
                    if not self.ticks:
                        sys.setprofile(None)
                        threading.setprofile(None)
                if phase == "newton_adapter":
                    self._record("newton_adapter_excluding_solver", wall - solver_wall, cpu - solver_cpu)
                elif phase == "newton_solver":
                    parent = frame.f_back
                    while parent is not None:
                        p = state.active.get(id(parent))
                        if p is not None and p[0] == "newton_adapter":
                            state.active[id(parent)] = (*p[:3], p[3] + wall, p[4] + cpu)
                            break
                        parent = parent.f_back
        elif event == "c_call":
            if getattr(arg, "__module__", "") == "mujoco._functions" and getattr(arg, "__name__", "") == "mj_step":
                key = (id(frame), id(arg))
                state.c_active.setdefault(key, []).append((time.perf_counter_ns(), time.thread_time_ns()))
        elif event in ("c_return", "c_exception"):
            key = (id(frame), id(arg))
            starts = state.c_active.get(key)
            if starts:
                started, cpu_started = starts.pop()
                if not starts:
                    del state.c_active[key]
                caller = os.path.basename(frame.f_code.co_filename)
                phase = "mujoco_step_inside_newton" if caller == "solver_mujoco.py" else "native_mujoco_step"
                self._record(phase, time.perf_counter_ns() - started, time.thread_time_ns() - cpu_started)

    def report(self):
        result = {}
        with self.lock:
            samples = {name: {**value, "wall": value["wall"][:], "cpu": value["cpu"][:]}
                       for name, value in self.samples.items()}
        for phase, sample in sorted(samples.items()):
            wall, cpu = sample["wall"], sample["cpu"]
            gap = [max(w - c, 0) for w, c in zip(wall, cpu)]
            result[phase] = {
                "count": sample["count"], "recorded": len(wall),
                "truncated": sample["count"] > len(wall),
                "wall_ms": {f"p{label}": percentile(wall, p) for label, p in
                            (("50", .5), ("95", .95), ("99", .99), ("99_9", .999))},
                "cpu_ms": {f"p{label}": percentile(cpu, p) for label, p in
                           (("50", .5), ("95", .95), ("99", .99), ("99_9", .999))},
                "wall_minus_cpu_ms": {f"p{label}": percentile(gap, p) for label, p in
                                      (("50", .5), ("95", .95), ("99", .99), ("99_9", .999))},
            }
            result[phase]["wall_ms"]["max"] = sample["wall_max"] / 1e6
            result[phase]["cpu_ms"]["max"] = sample["cpu_max"] / 1e6
            result[phase]["wall_minus_cpu_ms"]["max"] = sample["gap_max"] / 1e6
        return {
            "diagnostic_only": True, "pid": os.getpid(), "started_unix_s": self.started,
            "profiling_started_unix_s": self.profiling_started,
            "finished_unix_s": time.time(), "argv": sys.argv, "max_samples_per_phase": self.max_samples,
            "notes": ["Inclusive timings overlap and must not be summed.",
                      "Only the first max_samples_per_phase calls contribute to percentiles; maxima cover all calls.",
                      "Wall minus thread CPU includes blocking, preemption and profiler overhead, not just scheduling.",
                      "The adapter-excluding-solver interval also includes checks and state refresh.",
                      "The station GUI runs in another process, so its drawing is not measured here.",
                      "Profiling begins on the first physics tick and does not trace pre-existing worker threads.",
                      "Missing phases were not observed and do not establish zero cost."],
            "phases": result,
        }


def bootstrap(output, max_samples, ticks=0):
    """Install profiling in the simulator child; called from temporary sitecustomize."""
    if Path(sys.argv[0]).name != "run_uuv_mujoco.py":
        return
    profiler = PhaseProfiler(max_samples)
    profiler.ticks = ticks
    original_import = builtins.__import__

    def instrument_import(*args, **kwargs):
        module = original_import(*args, **kwargs)
        runtime = sys.modules.get("sim.runtime.simulation_step_runtime")
        cls = getattr(runtime, "SimulationStepRuntime", None)
        if cls is not None and builtins.__import__ is instrument_import:
            original_step = cls.run_step

            def first_step(self, *step_args, **step_kwargs):
                # A runtime may retain a bound callback across all ticks.
                if profiler.profiling_started is not None:
                    return original_step(self, *step_args, **step_kwargs)
                cls.run_step = original_step
                profiler.profiling_started = time.time()
                sys.setprofile(profiler)
                threading.setprofile(profiler)
                return original_step(self, *step_args, **step_kwargs)

            cls.run_step = first_step
            builtins.__import__ = original_import
        return module

    builtins.__import__ = instrument_import

    def finish():
        sys.setprofile(None)
        threading.setprofile(None)
        if builtins.__import__ is instrument_import:
            builtins.__import__ = original_import
        with open(output, "x", encoding="utf-8") as stream:
            json.dump(profiler.report(), stream, indent=2)
            stream.write("\n")

    atexit.register(finish)
    if signal.getsignal(signal.SIGTERM) == signal.SIG_DFL:
        def terminate(signum, frame):
            raise SystemExit(128 + signum)
        signal.signal(signal.SIGTERM, terminate)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--max-samples", type=int, default=250_000)
    parser.add_argument("--ticks", type=int, default=0, help="Stop profiling after N physics ticks (0 for unlimited)")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command
    if command and command[0] == "--":
        command = command[1:]
    if not command or args.max_samples < 1 or args.ticks < 0:
        parser.error("provide a command, positive --max-samples and non-negative --ticks")
    output = args.output.resolve()
    if output.exists():
        parser.error(f"output already exists: {output}")
    if not output.parent.is_dir():
        parser.error(f"output directory does not exist: {output.parent}")
    with tempfile.TemporaryDirectory(prefix="uuv-phase-profile-") as private:
        root = str(Path(__file__).resolve().parents[1])
        source = ("import sys\n"
                  f"sys.path.insert(0, {root!r})\n"
                  "from tools.profile_station_phases import bootstrap\n"
                  f"bootstrap({str(output)!r}, {args.max_samples}, {args.ticks})\n")
        Path(private, "sitecustomize.py").write_text(source, encoding="utf-8")
        env = os.environ.copy()
        env["PYTHONPATH"] = os.pathsep.join(filter(None, (private, env.get("PYTHONPATH"))))
        result = subprocess.run(command, env=env, check=False)
    if not output.exists():
        print("No profile was written. The simulator child may not have started or exited normally.", file=sys.stderr)
    return result.returncode


if __name__ == "__main__":
    raise SystemExit(main())
