"""Offline finite-candidate multihorizon calibration using the production PWM replay.

No deployed configuration is modified. Regression recordings never select a model.
Step timings exclude sensor publication and startup; they are exploratory shared-host
measurements, not evidence of full-loop real-time compliance.
"""
from __future__ import annotations

import argparse
from contextlib import redirect_stdout
from importlib.metadata import version
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REPLAY = ROOT / "uuv_mujoco/real2sim"
sys.path.insert(0, str(REPLAY))
import evaluate_bag as replay
from onboard_bag import CHANNELS, EVALUATION, RESERVED, convert_trial, read_trial
from replay_recorded_pwm_plant import RUNTIME, sha256

HORIZONS = (1., 3., 5., 10.)
TRAINING = ("random", "circle", "5m", "10m", "15m")
CONFIG = RUNTIME / "config/sim_profiles_bluerov2.json"


def candidates():
    """Replace each CFD translation axis independently, then bracket heave damping."""
    from copy import deepcopy
    from physics.sim_profile_helpers import load_sim_profiles
    profiles, warning = load_sim_profiles(CONFIG)
    if warning:
        raise ValueError(warning)
    standard = profiles["bluerov2_standard"]
    cfd = profiles["bluerov2_cfd"]
    result = {"standard": deepcopy(standard), "cfd": deepcopy(cfd)}
    for axis, name in enumerate(("x", "y", "z")):
        candidate = deepcopy(standard)
        for key in ("linear_damping_linear", "quadratic_damping_linear"):
            candidate[key][axis] = cfd[key][axis]
        result["cfd_" + name] = candidate
    for factor in (.5, 2.):
        candidate = deepcopy(standard)
        for key in ("linear_damping_linear", "quadratic_damping_linear"):
            candidate[key][2] *= factor
        result["heave_" + str(factor)] = candidate
    result["previous_dfki_fit"] = deepcopy(profiles["bluerov2_dfki_calibrated"])
    return result


def validate_split(names, split):
    if split not in ("training", "regression"):
        raise ValueError("Unknown data split")
    expected = set(TRAINING if split == "training" else EVALUATION)
    if not names or len(names) != len(set(names)) or not set(names) <= expected:
        raise ValueError("Trial is outside the preassigned split or duplicated")
    if set(TRAINING) != set(RESERVED) or set(TRAINING) & set(EVALUATION):
        raise ValueError("Replay split contract changed")


def validate_sources(sources):
    """Reject source relabeling and duplicate PWM across both assigned splits."""
    seen = set()
    for trial, source in sources.items():
        digest = source["source_sha256"]["rc-out"]
        if source["trial"] != trial or not digest or digest in seen:
            raise ValueError("Source trial mismatch or duplicate PWM across splits")
        seen.add(digest)


def horizon_metrics(pressure, rates):
    """Cumulative RMSE at capture times; equal weight per horizon and observable."""
    result = {}
    relative = (pressure[:, 1:] - pressure[0, 1:]) / (replay.RHO * replay.G)
    for horizon in HORIZONS:
        pmask = pressure[:, 0] <= horizon + 1e-8
        rmask = rates[:, 0] <= horizon + 1e-8
        if not pmask.any() or not rmask.any():
            raise ValueError("Missing samples for a requested horizon")
        result[str(int(horizon))] = {
            "relative_depth_m": replay._summary(relative[pmask]),
            "pressure_pa": replay._summary(pressure[pmask, 1:]),
            "rates_rad_s": replay._summary(rates[rmask, 1:]),
        }
    return result


def aggregate(windows):
    result = {}
    objectives = []
    for horizon in HORIZONS:
        key = str(int(horizon))
        result[key] = {}
        for metric in ("relative_depth_m", "pressure_pa", "rates_rad_s"):
            rows = [w["horizons"][key][metric] for w in windows]
            n = sum(r["n"] for r in rows)
            rmse = np.sqrt(sum(r["n"] * np.square(r["rmse"]) for r in rows) / n)
            result[key][metric] = {"n": n, "rmse": rmse.tolist()}
        # Prespecified scales in meters and rad/s, not estimated from regression.
        depth = np.array(result[key]["relative_depth_m"]["rmse"]) / .5
        rates = np.array(result[key]["rates_rad_s"]["rmse"]) / .2
        objectives.append(float((np.mean(depth**2) + np.mean(rates**2)) / 2))
    costs = np.concatenate([np.asarray(w["step_cost_ms"]) for w in windows])
    return {"horizons": result, "objective": float(np.mean(objectives)),
            "contact_steps": sum(w["contact_steps"] for w in windows),
            "cost": {"samples": len(costs), "p50_ms": float(np.percentile(costs, 50)),
                     "p99_ms": float(np.percentile(costs, 99)),
                     "over_budget_fraction": float(np.mean(costs > .5))}}


def select_model(scores, p99_budget_ms, max_over_budget_fraction):
    """Use a P99 limit and a strict fraction limit measured at fixed 0.5 ms."""
    if (not np.isfinite(p99_budget_ms) or p99_budget_ms <= 0
            or not np.isfinite(max_over_budget_fraction)
            or not 0 < max_over_budget_fraction <= 1):
        raise ValueError("Cost limits must be finite; P99 positive and fraction in (0, 1]")
    feasible = {k: v for k, v in scores.items()
                if v["cost"]["p99_ms"] <= p99_budget_ms
                and v["cost"]["over_budget_fraction"] < max_over_budget_fraction
                and np.isfinite(v["objective"])}
    return min(feasible, key=lambda k: (feasible[k]["objective"], k)) if feasible else None


def run_window(streams, start, folder, profile_file, engine, *, velocity_body=None, pose_samples=None):
    costs = []
    original = replay.create_runtime

    def create(args):
        args.profile_file = str(profile_file.resolve())
        if velocity_body is not None:
            velocity = np.asarray(velocity_body, dtype=float)
            if velocity.shape != (3,) or not np.isfinite(velocity).all():
                raise ValueError("Invalid release velocity")
            args.release_linear_velocity_body = velocity.tolist()
        runtime = list(original(args))
        initial = runtime[1]
        origin = float(initial.data.time)
        steps = runtime[4]
        count = 0

        def step(*args, **kwargs):
            nonlocal count
            before = time.perf_counter_ns()
            result = steps.run_step(*args, **kwargs)
            elapsed = (time.perf_counter_ns() - before) / 1e6
            count += 1
            if pose_samples is not None and count % 10 == 0:
                offset = initial.world_qpos_adr + 3
                pose_samples.append([float(initial.data.time) - origin, *initial.data.qpos[offset:offset+4]])
            if count > 100:
                costs.append(elapsed)
            return result

        runtime[4] = SimpleNamespace(run_step=step)
        return runtime

    with patch.object(replay, "create_runtime", create):
        row = replay._replay(streams, start, folder, "offline_candidate", engine)
    pressure = np.loadtxt(folder / "pressure.csv", delimiter=",", skiprows=1, ndmin=2)
    rates = np.loadtxt(folder / "rates.csv", delimiter=",", skiprows=1, ndmin=2)
    row["horizons"] = horizon_metrics(pressure, rates)
    row["step_cost_ms"] = costs
    np.savetxt(folder / "step_cost_ms.csv", costs, delimiter=",", header="step_ms", comments="")
    return row


def run_split(bags, output, profiles, split, engine, window_count):
    names = TRAINING if split == "training" else EVALUATION
    validate_split(names, split)
    records = {name: [] for name in profiles}
    sources = {}
    seen = set()
    for trial in names:
        bag = bags / trial
        source = json.loads((bag / "source.json").read_text())
        digest = source["source_sha256"]["rc-out"]
        if source["trial"] != trial or digest in seen:
            raise ValueError("Source trial mismatch or duplicate PWM")
        seen.add(digest)
        sources[trial] = {"source": source,
                          "bag_sha256": [sha256(p) for p in sorted(bag.glob("*.db3"))]}
        streams = read_trial(bag)
        start = max(a[0, 0] for a in streams.values())
        end = min(a[-1, 0] for a in streams.values())
        if end - start < 30:
            raise ValueError("Need at least 30 seconds for fixed windows")
        fractions = replay.FRACTIONS[:window_count]
        for name, profile in profiles.items():
            for index, fraction in enumerate(fractions):
                folder = output / split / name / trial / str(index)
                row = run_window(streams, start + fraction * (end - start), folder, profile, engine)
                row["trial"] = trial
                records[name].append(row)
            print(f"{split} {name} {trial} complete", file=sys.stderr, flush=True)
    return {"sources": sources, "windows": records,
            "pooled": {name: aggregate(rows) for name, rows in records.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--engine", default="newton-mujoco", choices=("mujoco", "newton-mujoco"))
    parser.add_argument("--training-windows", type=int, choices=(1, 3), default=1)
    parser.add_argument("--p99-budget-ms", type=float, default=.5,
                        help="Independent P99 step-time ceiling in ms")
    parser.add_argument("--max-over-budget-fraction", type=float, default=.01,
                        help="Strict upper bound on the fraction exceeding fixed 0.5 ms")
    parser.add_argument("--candidates", nargs="+", default=None)
    args = parser.parse_args()
    try:
        select_model({}, args.p99_budget_ms, args.max_over_budget_fraction)
    except ValueError as exc:
        parser.error(str(exc))
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(replay.RHO),
        ROS2_UUV_BAR30_GRAVITY=str(replay.G),
        ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(replay.SURFACE_PA),
        UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
        ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
        UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")
    available = candidates()
    chosen = args.candidates or list(available)
    if any(k not in available for k in chosen):
        parser.error("Unknown candidate")
    profile_paths = {}
    for name in chosen:
        path = args.output / (name + ".json")
        path.write_text(json.dumps({"offline_candidate": available[name]}, indent=2))
        profile_paths[name] = path
    bags = args.output / "bags"
    bags.mkdir()
    for name in (*TRAINING, *EVALUATION):
        convert_trial(args.raw / name, bags / name)
    validate_sources({name: json.loads((bags / name / "source.json").read_text())
                      for name in (*TRAINING, *EVALUATION)})
    result = {"engine": args.engine, "versions": {k: version(k) for k in ("mujoco", "newton", "warp-lang")},
              "config_sha256": sha256(CONFIG),
              "profile_sha256": {k: sha256(v) for k, v in profile_paths.items()},
              "training_trials": TRAINING, "regression_trials": EVALUATION,
              "regression_independent": False, "timing_scope": "run_step only; shared-host exploratory",
              "objective_scales": {"depth_m": .5, "body_rates_rad_s": .2},
              "horizons_s": HORIZONS, "training_windows_per_trial": args.training_windows,
              "cost_constraints": {"p99_ms": args.p99_budget_ms,
                                   "over_0.5ms_fraction": args.max_over_budget_fraction}}
    with (args.output / "runtime.log").open("w") as log, redirect_stdout(log):
        result["training"] = run_split(bags, args.output, profile_paths, "training",
                                       args.engine, args.training_windows)
        training = result["training"]["pooled"]
        winner = min(training, key=lambda k: (training[k]["objective"], k))
        selected = select_model(training, args.p99_budget_ms, args.max_over_budget_fraction)
        result.update(accuracy_selected=winner, exploratory_cost_selected=selected,
                      deployed=False, promotion_authorized=False)
        # Freeze selection before opening any regression replay.
        (args.output / "training_selection.json").write_text(json.dumps(result, indent=2, allow_nan=False))
        regression_names = list(dict.fromkeys(k for k in ("standard", "cfd", winner, selected) if k in profile_paths))
        result["regression"] = run_split(bags, args.output,
            {k: profile_paths[k] for k in regression_names}, "regression", args.engine, 3)
    (args.output / "results.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps({k: result[k] for k in ("accuracy_selected", "exploratory_cost_selected")}, indent=2))


if __name__ == "__main__":
    main()
