"""Offline native/Newton physics-rate comparison, without an FCU or wall pacing.

The test-only model override runs before MjData, physics callbacks and solver
creation. This deliberately bypasses the deployed minimum-step policy, without
changing that policy. Budget exceedance is measured compute time, not a scheduled
release deadline miss. Input timestamps and sensor capture clocks are unchanged.
"""
from contextlib import redirect_stdout
import argparse
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import calibrate_horizons as cal
from calibrate_horizons import replay, read_trial, sha256


def override_timestep(model, rate_hz):
    if rate_hz not in (500, 1000, 2000):
        raise ValueError("Only 500, 1000 and 2000 Hz are assigned")
    model.opt.timestep = 1. / rate_hz


def timing_summary(costs_ms, dt, step_starts_ns, last_end_ns):
    costs = np.asarray(costs_ms)
    starts = np.asarray(step_starts_ns, dtype=np.int64)
    if len(costs) < 2 or len(costs) != len(starts) or not np.isfinite(costs).all():
        raise ValueError("Need paired finite post-warmup timing samples")
    periods_ms = np.diff(starts) / 1e6
    span_s = (last_end_ns - starts[0]) / 1e9
    return {
        "samples": len(costs), "compute_steps_s": float(1000. / costs.mean()),
        "loop_steps_s": float(len(costs) / span_s),
        "loop_rtf": float(len(costs) * dt / span_s),
        "step_p50_ms": float(np.percentile(costs, 50)),
        "step_p95_ms": float(np.percentile(costs, 95)),
        "step_p99_ms": float(np.percentile(costs, 99)),
        "compute_budget_ms": dt * 1000.,
        "compute_budget_exceeded_fraction": float(np.mean(costs > dt * 1000.)),
        "loop_interval_p99_ms": float(np.percentile(periods_ms, 99)),
        "loop_interval_budget_exceeded_fraction": float(np.mean(periods_ms > dt * 1000.)),
        "scheduled_deadline_miss": None,
    }


def replay_modes(device, engine, graph, rates):
    """Validate requested solver/device combinations before creating outputs."""
    if device not in ("cpu", "cuda"):
        raise ValueError("Choose device cpu or cuda")
    if engine is not None and engine not in ("mujoco", "newton-mujoco"):
        raise ValueError("Unsupported replay engine")
    engines = (engine,) if engine else (("newton-mujoco",) if device == "cuda" else ("mujoco", "newton-mujoco"))
    if device == "cuda" and engines != ("newton-mujoco",):
        raise ValueError("CUDA requires newton-mujoco")
    if device == "cpu" and graph is True:
        raise ValueError("CUDA Graph requires the CUDA device")
    selected = tuple(rates) if rates else (500, 1000, 2000)
    if len(set(selected)) != len(selected) or any(rate not in (500, 1000, 2000) for rate in selected):
        raise ValueError("Rates must be unique and selected from 500, 1000 and 2000 Hz")
    return engines, selected, device == "cuda" and graph is not False


def actual_execution(steps, device, graph):
    """Verify the constructed driver matches the requested device and graph."""
    driver = steps.step_runtime.mujoco
    is_cuda = bool(getattr(driver, "resident_cuda", False))
    if is_cuda != (device == "cuda"):
        raise ValueError("Actual physics driver does not match requested device")
    if is_cuda:
        plant = driver.plant
        if (not plant.device.is_cuda or plant.solver.use_mujoco_cpu
                or plant.data.qpos.device != plant.device or bool(driver.graph) != graph):
            raise ValueError("CUDA solver or graph differs from the requested configuration")
        return {"actual_device": str(plant.device), "device_name": str(plant.device.name),
                "actual_cuda_graph": bool(driver.graph), "solver_backend": "Newton SolverMuJoCo MJWarp"}
    return {"actual_device": "cpu", "device_name": None, "actual_cuda_graph": False,
            "solver_backend": "Newton SolverMuJoCo CPU" if hasattr(driver, "solver") else "Native MuJoCo CPU"}


def run_window(streams, start, folder, engine, rate, warmup_s, device="cpu", graph=False):
    import run_uuv_mujoco as runner
    import sim.runtime.model_runtime_setup as model_setup
    original = replay.create_runtime
    costs, starts = [], []
    observed = {}
    selected_driver = []
    end_ns = 0

    def timestep(model, **unused):
        override_timestep(model, rate)

    def create(args):
        if args.sitl:
            raise ValueError("Offline comparison must not enable an FCU")
        args.device = device
        args.cuda_graph = graph
        runtime = list(original(args))
        initial, steps = runtime[1], runtime[4]
        selected_driver.append(steps.step_runtime.mujoco)
        dt = float(initial.model.opt.timestep)
        if abs(dt - 1. / rate) > 1e-12:
            raise ValueError("Actual physics timestep differs from requested rate")
        observed.update(actual_timestep_s=dt, actual_physics_hz=1. / dt,
                        fcu_enabled=False, physics_steps=0, reference_start_s=float(start),
                        requested_device=device, **actual_execution(steps, device, graph))
        warmup_steps = round(warmup_s / dt)
        observed.update(warmup_steps=warmup_steps, actual_warmup_s=warmup_steps * dt)

        def step(*args, **kwargs):
            nonlocal end_ns
            before_time = float(initial.data.time)
            before = time.perf_counter_ns()
            result = steps.run_step(*args, **kwargs)
            after = time.perf_counter_ns()
            if abs(float(initial.data.time) - before_time - dt) > 1e-9:
                raise ValueError("Integrator failed exact timestep advancement")
            observed["physics_steps"] += 1
            if observed["physics_steps"] > warmup_steps:
                costs.append((after - before) / 1e6)
                starts.append(before)
                end_ns = after
            return result

        runtime[4] = SimpleNamespace(run_step=step)
        return runtime

    with patch.object(model_setup, "_apply_timestep_override", timestep), patch.object(replay, "create_runtime", create):
        row = replay._replay(streams, start, folder, "bluerov2_standard", engine)
    if device == "cuda":
        plant = selected_driver[0].plant
        observed["cuda_graphs_captured"] = len(plant.graphs)
        observed["cuda_physics_steps"] = plant.steps
        if plant.steps != observed["physics_steps"] or bool(plant.graphs) != graph:
            raise RuntimeError("CUDA step count or captured graph state does not match the replay")
    pressure = np.loadtxt(folder / "pressure.csv", delimiter=",", skiprows=1, ndmin=2)
    rates = np.loadtxt(folder / "rates.csv", delimiter=",", skiprows=1, ndmin=2)
    np.savetxt(folder / "timing.csv", np.column_stack((starts, costs)), delimiter=",",
               header="step_start_perf_ns,compute_ms", comments="", fmt=["%.0f", "%.9f"])
    return {**row, **observed, "warmup_s": warmup_s,
            "horizons": cal.horizon_metrics(pressure, rates),
            "timing": timing_summary(costs, observed["actual_timestep_s"], starts, end_ns)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", type=Path, help="Existing nine calibration bags")
    parser.add_argument("output", type=Path)
    parser.add_argument("--regression-trial", choices=cal.EVALUATION, default="7m")
    parser.add_argument("--warmup-s", type=float, default=.5)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument("--engine", choices=("mujoco", "newton-mujoco"), default=None,
                        help="Default: both CPU engines, or Newton for CUDA")
    parser.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=None,
                        help="Enable or disable CUDA Graph; defaults on for CUDA")
    parser.add_argument("--rate", type=int, choices=(500, 1000, 2000), action="append",
                        help="Limit rates; repeat for multiple rates")
    args = parser.parse_args()
    if not np.isfinite(args.warmup_s) or not 0 < args.warmup_s < 9:
        parser.error("Warmup must be finite and between 0 and 9 seconds")
    try:
        engines, rates, graph = replay_modes(args.device, args.engine, args.cuda_graph, args.rate)
    except ValueError as exc:
        parser.error(str(exc))
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(replay.RHO),
        ROS2_UUV_BAR30_GRAVITY=str(replay.G),
        ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(replay.SURFACE_PA),
        UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
        ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
        UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")
    result = {"complete": False, "profile": "bluerov2_standard", "fcu_enabled": False,
              "requested_device": args.device, "requested_cuda_graph": graph,
              "requested_engines": list(engines), "requested_rates_hz": list(rates),
              "timing_scope": ("unpaced shared-host offline replay; run_step excludes sensor publication; "
                               "CUDA includes per-step stream synchronization and host state mirror"),
              "scheduled_deadline_miss": None,
              "regression_independent": False,
              "versions": {k: cal.version(k) for k in ("mujoco", "newton", "warp-lang")},
              "config_sha256": sha256(cal.CONFIG),
              "scene_sha256": sha256(cal.RUNTIME / "scenes/bluerov2_dfki_scene.xml"),
              "sources": {}, "windows": []}
    with (args.output / "runtime.log").open("w") as log, redirect_stdout(log):
        for trial in ("random", args.regression_trial):
            bag = args.bags / trial
            result["sources"][trial] = json.loads((bag / "source.json").read_text())
            result["sources"][trial]["bag_sha256"] = [sha256(p) for p in sorted(bag.glob("*.db3"))]
            streams = read_trial(bag)
            start = float(max(a[0, 0] for a in streams.values()))
            for engine in engines:
                for rate in rates:
                    folder = args.output / trial / engine / str(rate)
                    row = run_window(streams, start, folder, engine, rate, args.warmup_s, args.device, graph)
                    row.update(trial=trial, engine=engine, requested_physics_hz=rate)
                    result["windows"].append(row)
                    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
                    print(f"{trial} {engine} {rate} Hz complete", file=sys.stderr, flush=True)
    result["complete"] = True
    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(f"Completed {len(result['windows'])} windows; no FCU or wall pacing")


if __name__ == "__main__":
    main()
