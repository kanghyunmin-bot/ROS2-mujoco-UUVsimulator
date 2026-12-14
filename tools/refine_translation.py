"""Calibrate signed translational damping on recorded PWM, without timing shared workers."""
import argparse
import concurrent.futures
from contextlib import redirect_stdout
from copy import deepcopy
import json
import os
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from axis_ablation_accuracy import cal, load_extra_profile, pool_accuracy, replay_candidate_window


def blend(fitted, signed, xy, z):
    """Interpolate passive damping per axis while retaining the fitted rotor and trim parameters."""
    values = deepcopy(fitted)
    w = np.array([xy, xy, z], dtype=float)
    if not np.isfinite(w).all() or np.any((w < 0.) | (w > 1.)):
        raise ValueError("Weights must be in [0, 1]")
    for degree in ("linear", "quadratic"):
        key = degree + "_damping_linear"
        reverse = "negative_velocity_" + degree + "_damping"
        for k in (key, reverse):
            a = np.asarray(fitted.get(k, fitted[key]))
            b = np.asarray(signed[k])
            if a.shape != (3,) or b.shape != (3,) or not np.isfinite([a, b]).all() or np.min([a, b]) < 0:
                raise ValueError("Expected three nonnegative coefficients per direction")
            values[k] = ((1. - w) * a + w * b).tolist()
    values["profile_note"] = f"Offline prior interpolation, signed CFD weights XY={xy:g}, Z={z:g}"
    return values


def evaluate(job):
    frozen, folder, name, split, profile, count = job
    result = []
    folder.mkdir(parents=True, exist_ok=False)
    with (folder/"replay.log").open("w") as stream, redirect_stdout(stream):
        trials = cal.TRAINING if split == "training" else cal.EVALUATION
        cal.validate_split(trials, split)
        for trial in trials:
            streams = cal.read_trial(frozen / "bags" / trial)
            start = max(a[0, 0] for a in streams.values())
            end = min(a[-1, 0] for a in streams.values())
            if end-start < 30:
                raise ValueError("Need non-overlapping 10 s windows")
            for index, fraction in enumerate(cal.replay.FRACTIONS[:count]):
                row = replay_candidate_window(streams, start + fraction*(end-start),
                    folder/trial/str(index), profile, name)
                row["trial"] = trial
                result.append(row)
    return name, dict(windows=result, score=pool_accuracy(result))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("frozen_run", type=Path)
    p.add_argument("signed", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--jobs", type=int, choices=range(1, 5), default=1)
    args = p.parse_args()
    frozen, out = args.frozen_run.resolve(), args.output.resolve()
    fitted = load_extra_profile(frozen/"previous_dfki_fit.json")
    signed = load_extra_profile(args.signed)
    candidates = {f"xy{x:g}_z{z:g}": blend(fitted, signed, x, z)
                  for x in (0., .5, 1.) for z in (0., .5, 1.)}
    candidates["signed_standard"] = signed
    candidates["standard"] = load_extra_profile(frozen/"standard.json")
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS2_UUV_BAR30_WATER_DENSITY=str(cal.replay.RHO), ROS2_UUV_BAR30_GRAVITY=str(cal.replay.G),
        ROS2_UUV_BAR30_SURFACE_PRESSURE_PA=str(cal.replay.SURFACE_PA), UUV_RUN_MODE="plant_replay",
        ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1", ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
        UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0")
    truth = json.loads((frozen/"results.json").read_text())
    sources = {}
    for split, names in (("training", cal.TRAINING), ("regression", cal.EVALUATION)):
        for t in names:
            bag = frozen/"bags"/t
            sources[t] = dict(source=json.loads((bag/"source.json").read_text()),
                              bag_sha256=[cal.sha256(b) for b in sorted(bag.glob("*.db3"))])
            if sources[t] != truth[split]["sources"][t]:
                raise ValueError(f"Frozen data provenance changed for {t}")
    cal.validate_sources({k:v["source"] for k,v in sources.items()})
    paths = {}
    for name, profile in candidates.items():
        paths[name] = out/(name + ".json")
        paths[name].write_text(json.dumps(dict(offline_candidate=profile), allow_nan=False, indent=2))
    records = dict(frozen_inputs_sha256=cal.sha256(frozen/"results.json"), signed_sha256=cal.sha256(args.signed),
                   profiles={k:cal.sha256(v) for k,v in paths.items()}, measured_cost=False, independent_test=False,
                   engine="newton-mujoco", horizons_s=cal.HORIZONS, deployed=False)
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for split, count in (("training", 1), ("regression", 3)):
            names = list(candidates) if split == "training" else list(dict.fromkeys(
                ("standard", "signed_standard", "xy0_z0", records["accuracy_selected"])))
            jobs = [(frozen, out/split/k, k, split, paths[k], count) for k in names]
            records[split] = dict(pool.map(evaluate, jobs))
            if split == "training":
                records["accuracy_selected"] = min(names, key=lambda k: (records[split][k]["score"]["objective"], k))
                (out/"selection.json").write_text(json.dumps(records, allow_nan=False, indent=2))
                print("Frozen training choice", records["accuracy_selected"], flush=True)
    (out/"results.json").write_text(json.dumps(records, allow_nan=False, indent=2))
    print("Completed both splits without timing or promotion", flush=True)


if __name__ == "__main__":
    main()
