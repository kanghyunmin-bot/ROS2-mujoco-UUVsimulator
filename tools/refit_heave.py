"""Bounded heave refit on DFKI training bags and a locked regression replay.

Run with python -m tools.refit_heave. Only the serial confirmation measures
exploratory step cost. Neither the optimizer nor the evaluation deploys a fit.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from copy import deepcopy
from datetime import datetime, timezone
from functools import lru_cache
from importlib.metadata import version
from itertools import product
import json
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from tools import calibrate_horizons as cal
from tools.score_real2sim import SCALES, TRAINING, digest, score_windows


def save(path, value):
    with path.open("x") as file:
        json.dump(value, file, indent=2, allow_nan=False)
        file.write("\n")


def heave_velocity(streams, start):
    """Estimate ENU up speed from preceding pressure only, returned in FLU [m/s]."""
    pressure = streams["pressure2"]
    rows = pressure[(pressure[:, 0] >= start - .8) & (pressure[:, 0] <= start)]
    if len(rows) < 5 or np.ptp(rows[:, 0]) < .4:
        return np.zeros(3)
    t = rows[:, 0] - np.mean(rows[:, 0])
    slope = t @ (rows[:, 1] - rows[:, 1].mean()) / (t @ t)
    up = -slope / (cal.replay.RHO * cal.replay.G)
    rotation = Rotation.from_euler("xyz", cal.replay._last(streams["attitude"], start)[:3])
    return rotation.inv().apply([0., 0., up])


def attitude_errors(poses, attitude, start):
    """Wrapped RPY and shortest rotation error [rad] at model state times [s]."""
    rows = np.asarray(poses)
    t = rows[:, 0]
    if not np.isfinite(rows).all() or np.any(np.diff(t) <= 0.) or t[-1] < 9.99:
        raise ValueError("Invalid pose trace")
    estimated = Rotation.from_quat(rows[:, [2, 3, 4, 1]])
    reference = Slerp(attitude[:, 0], Rotation.from_euler("xyz", attitude[:, 1:4]))(start + t)
    diff = estimated.as_euler("xyz") - reference.as_euler("xyz")
    wrapped = np.arctan2(np.sin(diff), np.cos(diff))
    return np.column_stack((t, wrapped, (reference.inv() * estimated).magnitude()))


def grid():
    """Hold angular and horizontal coefficients fixed within the heave search."""
    profiles = cal.candidates()
    prior = profiles["previous_dfki_fit"]
    standard = profiles["standard"]
    result = {"standard": (standard, False), "prior": (prior, False)}
    for blend, buoyancy, multiplier in product((0., .25, .5), (-.005, 0., .005), (.9, 1., 1.1)):
        p = deepcopy(prior)
        for key in ("linear_damping_linear", "quadratic_damping_linear"):
            p[key][2] = (1. - blend) * prior[key][2] + blend * standard[key][2]
        p["buoyancy_scale"] += buoyancy
        for name in ("ver_lf", "ver_rf"):
            p["thruster_direct_gain_scales"][name] *= multiplier
        name = f"z{blend:.2f}_b{buoyancy:+.3f}_v{multiplier:.1f}"
        if (blend, buoyancy, multiplier) == (0., 0., 1.):
            name = "prior_seeded"
        result[name] = (p, True)
    return result


def provenance(bags):
    sources = {}
    for name in (*cal.TRAINING, *cal.EVALUATION):
        folder = bags / name
        files = sorted(folder.glob("*.db3"))
        if not files:
            raise ValueError(f"No SQLite bag for {name}")
        sources[name] = dict(source=json.loads((folder / "source.json").read_text()),
                             bag_sha256=[cal.sha256(path) for path in files])
    cal.validate_sources({k: v["source"] for k, v in sources.items()})
    hashes = [h for v in sources.values() for h in v["bag_sha256"]]
    if len(hashes) != len(set(hashes)):
        raise ValueError("Duplicate bag across assigned runs")
    return sources


@lru_cache(maxsize=9)
def streams_for(folder):
    return cal.read_trial(folder)


def trial_windows(bags, root, name, trial, seeded, engine, confirm):
    streams = streams_for(bags / trial)
    first = max(a[0, 0] for a in streams.values())
    end = min(a[-1, 0] for a in streams.values())
    if end - first < 30.:
        raise ValueError("Need at least three disjoint 10 second windows")
    path = root / name / trial
    path.mkdir(parents=True)
    rows = []
    with (path / "runtime.log").open("x") as log, redirect_stdout(log):
        for index, fraction in enumerate(cal.replay.FRACTIONS):
            start = first + fraction * (end - first)
            folder = path / str(index)
            velocity = heave_velocity(streams, start) if seeded else np.zeros(3)
            poses = [] if confirm else None
            row = cal.run_window(streams, start, folder, root.parent / f"{name}.json", engine,
                                 velocity_body=velocity, pose_samples=poses)
            if row["timestep_s"] != .001:
                raise ValueError("Unexpected physical step size")
            row.update(trial=trial, velocity_body_mps=velocity.tolist(), index=index)
            if confirm:
                angles = attitude_errors(poses, streams["attitude"], start)
                np.savetxt(folder / "attitude.csv", angles, delimiter=",", comments="",
                           header="t_s,roll_rad,pitch_rad,yaw_rad,geodesic_rad")
                row["attitude_rad"] = cal.replay._summary(angles[:, 1:])
            else:
                del row["step_cost_ms"]
            rows.append(row)
    return rows


def training_task(args):
    bags, root, name, trial, seeded = args
    cal.validate_split([trial], "training")
    return name, trial_windows(bags, root, name, trial, seeded, "mujoco", False)


def choose(scores):
    """Minimize the registered multihorizon objective on the training split only."""
    if set(scores) != set(grid()) or not all(np.isfinite(v["objective"]) for v in scores.values()):
        raise ValueError("Incomplete or nonfinite training grid")
    return min(scores, key=lambda k: (scores[k]["objective"], k))


def setup_environment():
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(cal.replay.RHO),
                      ROS2_UUV_BAR30_GRAVITY=str(cal.replay.G),
                      ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(cal.replay.SURFACE_PA),
                      UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
                      ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
                      UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")


def search(bags, output, workers):
    output.mkdir(parents=True, exist_ok=False)
    candidates = grid()
    for name, (profile, _) in candidates.items():
        save(output / f"{name}.json", {"offline_candidate": profile})
    contract = dict(sources=provenance(bags), horizons_s=cal.HORIZONS, scales=SCALES,
                    training=cal.TRAINING, regression=cal.EVALUATION, fractions=cal.replay.FRACTIONS,
                    regression_independent=False, deployed=False, engine="mujoco",
                    versions={k: version(k) for k in ("mujoco", "numpy", "scipy", "rosbags", "newton", "warp-lang")},
                    selection="minimum training objective, then lexicographic candidate name",
                    profile_hashes={k: cal.sha256(output / f"{k}.json") for k in candidates},
                    estimated_velocity={k: v[1] for k, v in candidates.items()},
                    step_timing="excluded from parallel search")
    save(output / "contract.json", contract)
    tasks = [(bags, output / "search", k, t, v[1]) for k, v in candidates.items() for t in cal.TRAINING]
    rows = {name: [] for name in candidates}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for name, windows in pool.map(training_task, tasks):
            rows[name].extend(windows)
            print(name, windows[0]["trial"], flush=True)
    scores = {k: score_windows(v, TRAINING) for k, v in rows.items()}
    selected = choose(scores)
    save(output / "training.json", rows)
    frozen = dict(created_utc=datetime.now(timezone.utc).isoformat(), contract_sha256=digest(contract),
                  training_sha256=digest(rows), scores=scores, selected=selected)
    save(output / "freeze.json", frozen)
    print("Frozen selection", selected, cal.sha256(output / "freeze.json"), flush=True)



def check_freeze(bags, output):
    """Fail before any regression replay if assigned inputs or fitted scores changed."""
    contract, training, frozen = [json.loads((output / name).read_text())
                                  for name in ("contract.json", "training.json", "freeze.json")]
    profiles = grid()
    if (contract["sources"] != provenance(bags) or frozen["contract_sha256"] != digest(contract)
            or frozen["training_sha256"] != digest(training)
            or contract["estimated_velocity"] != {k: v[1] for k, v in profiles.items()}):
        raise ValueError("Selection or input provenance changed")
    for name, (profile, _) in profiles.items():
        path = output / f"{name}.json"
        if (cal.sha256(path) != contract["profile_hashes"][name]
                or json.loads(path.read_text()) != {"offline_candidate": profile}):
            raise ValueError("Frozen profile changed")
    scores = {k: score_windows(v, TRAINING) for k, v in training.items()}
    if frozen["scores"] != scores or frozen["selected"] != choose(scores):
        raise ValueError("Training selection mismatch")
    return frozen["selected"]


def confirm(bags, output, engine):
    selected = check_freeze(bags, output)
    profiles = grid()
    names = list(dict.fromkeys(("standard", "prior", "prior_seeded", selected)))
    result = dict(selected=selected, freeze_sha256=cal.sha256(output / "freeze.json"),
                  engine=engine, deployed=False, regression_independent=False,
                  timing_scope="serial offline step only, first 100 ticks excluded per window")
    for split, trials in (("training", cal.TRAINING), ("regression", cal.EVALUATION)):
        cal.validate_split(trials, split)
        root = output / f"{engine}-{split}"
        root.mkdir()
        records = {k: [] for k in names}
        for trial in trials:
            for name in names:
                rows = trial_windows(bags, root, name, trial, profiles[name][1], engine, True)
                records[name].extend(rows)
                print(split, name, trial, flush=True)
        pooled = {k: cal.aggregate(v) for k, v in records.items()}
        for windows in records.values():
            for row in windows:
                del row["step_cost_ms"]
        result[split] = dict(windows=records, pooled=pooled)
        if split == "training":
            result["exploratory_cost_choice"] = cal.select_model(pooled, .5, .01)
            save(output / f"{engine}-confirmation.json", result)
    save(output / f"{engine}-results.json", result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("search", "confirm"))
    parser.add_argument("bags", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--engine", choices=("mujoco", "newton-mujoco"), default="newton-mujoco")
    args = parser.parse_args()
    setup_environment()
    if args.mode == "search":
        search(args.bags, args.output, args.workers)
    else:
        confirm(args.bags, args.output, args.engine)


if __name__ == "__main__":
    main()
