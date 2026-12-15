"""Select a BlueROV2 CAD fit on 30 s training replays, then run locked regression."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import json
import math
import multiprocessing
from pathlib import Path
import subprocess

from tools import blue_initial_fit as blue

fit = blue.yaw.fit
SIGNALS = ("yaw_rad", "relative_depth_m", "yaw_rate_rad_s")


def profiles(base):
    """Bound effective yaw and vertical damping around the prior offline fit."""
    result = {}
    for yaw, torque, drag, shrink in (
        ("prior", 1., 1., 0.), ("torque", .85, 1., 0.), ("drag", 1., 1.2, 0.),
        ("joint", 1.15, 1.3, 0.), ("symmetric", 1., 1., .25),
    ):
        for heave in (.8, 1., 1.2):
            name = "baseline" if yaw == "prior" and heave == 1. else f"{yaw}-z{heave:.1f}"
            profile = result[name] = deepcopy(base)
            p = profile["offline_candidate"]
            p["yaw_torque_scale"] *= torque
            p["linear_damping_angular"][2] *= drag
            for key in ("linear_damping_linear", "quadratic_damping_linear"):
                p[key][2] *= heave
            if shrink:
                gains = p["thruster_direct_gain_scales"]
                names = ("yaw_rf", "yaw_lf", "yaw_rr", "yaw_lr")
                mean = sum(gains[n] for n in names) / len(names)
                for motor in names:
                    gains[motor] += shrink * (mean - gains[motor])
    # Vertical damping alone left a signed pressure offset. Screen small
    # trim changes symmetrically while keeping both vertical motor gains fixed.
    for yaw, source in (("prior", "baseline"), ("joint", "joint-z1.0"), ("drag", "drag-z1.0")):
        for delta in (-.005, -.0025, .0025, .005):
            profile = result[f"{yaw}-b{delta:+.4f}"] = deepcopy(result[source])
            profile["offline_candidate"]["buoyancy_scale"] += delta
    return result


def choose(scores):
    """Require non-increasing training yaw/depth and at most 5% yaw-rate loss."""
    base = scores["baseline"]
    if base["contact_steps"]:
        raise ValueError("Baseline contact requires review")
    eligible = {}
    for name, record in scores.items():
        ratios = []
        for key in SIGNALS:
            metric, ref = record[key], base[key]
            if (metric["n"] != ref["n"] or metric["n"] <= 0 or not math.isfinite(metric["rmse"])
                    or metric["rmse"] < 0. or not 0. < ref["rmse"] < math.inf):
                raise ValueError("Invalid training samples")
            ratios.append(metric["rmse"] / ref["rmse"])
        if not record["contact_steps"] and max(ratios[:2]) <= 1. and ratios[2] <= 1.05:
            eligible[name] = (sum(x*x for x in ratios), name != "baseline", name)
    return min(eligible, key=eligible.get)


def _replay(args):
    bags, root, folder, trial, name = args
    _, row = blue.long_task((bags, folder / name, trial, root / (name + ".json"), "seeded"))
    return name, row


def _compare(pool, bags, root, split, names, trials):
    folder = root / split
    folder.mkdir()
    tasks = [(bags, root, folder, t, n) for n in names for t in trials]
    records = {n: [] for n in names}
    for name, row in pool.map(_replay, tasks):
        records[name].append(row)
        print(split, name, row["trial"], flush=True)
    scores = {}
    starts = None
    for name, rows in records.items():
        windows = [(r["trial"], r["start_s"]) for r in rows]
        if [t for t, _ in windows] != list(trials) or (starts is not None and windows != starts):
            raise ValueError("Unpaired 30 s windows")
        starts = windows
        metrics = blue.long_metrics(folder / name, {"seeded": rows})["seeded"]
        metrics["contact_steps"] = sum(r["contact_steps"] for r in rows)
        scores[name] = metrics
    fit.save(folder / "windows.json", records)
    return scores


def run(bags, prior, experiment, output, workers):
    """Replay from one second of observed history and retain all raw residuals."""
    bags, prior, experiment, output = (p.resolve() for p in (bags, prior, experiment, output))
    if not 1 <= workers <= 6 or any(output.is_relative_to(p) for p in (bags, prior, experiment)):
        raise ValueError("Use a fresh output outside the inputs and 1 to 6 workers")
    blue.yaw.check_freeze(bags, prior, experiment)
    output.mkdir(parents=True, exist_ok=False)
    candidates = profiles(blue.cad_profile(experiment))
    for name, profile in candidates.items():
        fit.save(output / (name + ".json"), profile)

    def fingerprint():
        return {k: fit.cal.sha256(output / (k + ".json")) for k in candidates}

    hashes = fingerprint()
    source = fit.cal.sha256(experiment / "freeze.json")
    meta = dict(source_sha256=source, profiles=hashes, train=list(fit.cal.TRAINING),
                evaluation=list(fit.cal.EVALUATION), seconds=30, start="common start + 1 s",
                history="causal PWM and terminal voltage", engine="newton-mujoco",
                revision=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
                script_sha256=fit.cal.sha256(Path(__file__)))
    fit.save(output / "contract.json", meta)
    with ProcessPoolExecutor(workers, mp_context=multiprocessing.get_context("spawn")) as pool:
        training = _compare(pool, bags, output, "training", candidates, fit.cal.TRAINING)
        selected = choose(training)
        lock = output / "freeze.json"
        fit.save(lock, dict(selected=selected, training=training, contract_sha256=fit.digest(meta),
                            windows_sha256=fit.cal.sha256(output / "training/windows.json")))
        freeze_hash = fit.cal.sha256(lock)
        if fingerprint() != hashes:
            raise ValueError("Profile changed during training")
        print("Locked training selection", selected, flush=True)
        names = list(dict.fromkeys(("baseline", selected)))
        regression = _compare(pool, bags, output, "regression", names, fit.cal.EVALUATION)

    blue.yaw.check_freeze(bags, prior, experiment)
    if (fit.cal.sha256(lock) != freeze_hash or fingerprint() != hashes
            or fit.cal.sha256(experiment / "freeze.json") != source
            or json.loads((output / "contract.json").read_text()) != meta
            or fit.cal.sha256(output / "training/windows.json") != json.loads(lock.read_text())["windows_sha256"]):
        raise ValueError("Frozen fit inputs changed")
    result = dict(selected=selected, metrics=regression, freeze_sha256=freeze_hash,
                  deployed=False, regression_independent=False)
    fit.save(output / "result.json", result)
    print(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("bags", "prior", "experiment", "output"):
        parser.add_argument(arg, type=Path)
    parser.add_argument("--workers", type=int, default=4)
    run(**vars(parser.parse_args()))
