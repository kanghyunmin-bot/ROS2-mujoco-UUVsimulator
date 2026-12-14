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


def run_window(streams, start, folder, engine, rate, warmup_s):
    import run_uuv_mujoco as runner
    import sim.runtime.model_runtime_setup as model_setup
    original = replay.create_runtime
    costs, starts = [], []
    observed = {}
    end_ns = 0

    def timestep(model, **unused):
        override_timestep(model, rate)

    def create(args):
        if args.sitl:
            raise ValueError("Offline comparison must not enable an FCU")
        runtime = list(original(args))
        initial, steps = runtime[1], runtime[4]
        dt = float(initial.model.opt.timestep)
        if abs(dt - 1. / rate) > 1e-12:
            raise ValueError("Actual physics timestep differs from requested rate")
        observed.update(actual_timestep_s=dt, actual_physics_hz=1. / dt,
                        fcu_enabled=False, physics_steps=0)
        warmup_steps = round(warmup_s / dt)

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
    args = parser.parse_args()
    if not np.isfinite(args.warmup_s) or not 0 < args.warmup_s < 9:
        parser.error("Warmup must be finite and between 0 and 9 seconds")
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(replay.RHO),
        ROS2_UUV_BAR30_GRAVITY=str(replay.G),
        ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(replay.SURFACE_PA),
        UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
        ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
        UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")
    result = {"complete": False, "profile": "bluerov2_standard", "fcu_enabled": False,
              "timing_scope": "unpaced shared-host offline replay; compute excludes sensor publication",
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
            for engine in ("mujoco", "newton-mujoco"):
                for rate in (500, 1000, 2000):
                    folder = args.output / trial / engine / str(rate)
                    row = run_window(streams, start, folder, engine, rate, args.warmup_s)
                    row.update(trial=trial, engine=engine, requested_physics_hz=rate)
                    result["windows"].append(row)
                    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
                    print(f"{trial} {engine} {rate} Hz complete", file=sys.stderr, flush=True)
    result["complete"] = True
    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print("Completed 12 windows; no FCU or wall pacing")


if __name__ == "__main__":
    main()
