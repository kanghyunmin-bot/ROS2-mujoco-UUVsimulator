"""Aggregate paired, fixed-window sensor residuals without choosing a winner."""
import argparse
import json
from pathlib import Path
import numpy as np

METRICS = ("pressure_pa", "relative_depth_m", "rates_rad_s")


def _pool(rows):
    result = {}
    for k in METRICS:
        count = sum(row[k]["n"] for row in rows)
        mse = sum(row[k]["n"] * np.square(row[k]["rmse"]) for row in rows) / count
        bias = sum(row[k]["n"] * np.array(row[k]["bias"]) for row in rows) / count
        result[k] = dict(n=count, rmse=np.sqrt(mse).tolist(), bias=bias.tolist())
    result["contact_steps"] = sum(r["contact_steps"] for r in rows)
    return result


def compare(baseline, candidate):
    """Reject unpaired replays, duplicate PWM trials and changed evaluation windows."""
    trials = {}
    pool = {"bluerov2_standard": [], "bluerov2_cfd": []}
    seen = set()
    metadata = None
    for trial in ("7m", "12m", "14m", "serpentine"):
        a, b = [json.loads((p/trial/"scores.json").read_text()) for p in [baseline, candidate]]
        if (a["source"] != b["source"] or a["source"]["trial"] != trial
                or a["bag_sha256"] != b["bag_sha256"] or not a["bag_sha256"]
                or a["seconds"] != b["seconds"] or a["seconds"] != 10
                or a["config_sha256"] != b["config_sha256"]
                or len(a["windows"]) != 3 or len(b["windows"]) != 3):
            raise ValueError("Input, profile file or duration changed")
        for record in (a, b):
            run = {key: record.get(key) for key in ("engine", "versions", "config_sha256")}
            run["timesteps_s"] = [w.get("timestep_s") for w in record["windows"]]
            if metadata is not None and run != metadata:
                raise ValueError("Engine, version or physics timestep changed")
            metadata = run
        key = a["source"]["source_sha256"]["rc-out"]
        if key in seen:
            raise ValueError("Duplicate PWM recording")
        seen.add(key)
        for wa, wb in zip(a["windows"], b["windows"]):
            if wa["start_s"] != wb["start_s"] or any(wa[k]["n"] != wb[k]["n"] for k in METRICS):
                raise ValueError("Unpaired samples")
        trials[trial] = dict(pwm_sha256=key, starts_s=[r["start_s"] for r in a["windows"]])
        for name, record in zip(pool, (a, b)):
            if name != record["profile"]:
                raise ValueError("Incorrect reference/candidate pair")
            pool[name].extend(record["windows"])
            trials[trial][name] = _pool(record["windows"])
    if metadata["engine"] is None:
        metadata["engine"] = "unrecorded"
    return dict(trials=trials, **metadata,
                pooled={k: _pool(v) for k, v in pool.items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = compare(args.baseline, args.candidate)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print(result["pooled"])
