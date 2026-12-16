"""Export paired, signed residuals from frozen Standard CAD horizon fits."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def paired(baseline, candidate, rho_g):
    """Preserve each stream's own time grid and the common first pressure reference."""
    result = {}
    for name, suffix in (("attitude", "_rad"), ("rates", "_rate_rad_s"), ("pressure", "_m")):
        a, b = (np.loadtxt(p / (name + ".csv"), delimiter=",", skiprows=1, ndmin=2)
                for p in (baseline, candidate))
        if (a.shape != b.shape or len(a) < 2 or not np.all(np.isfinite([a, b]))
                or np.any(np.diff(a[:, 0]) <= 0) or not np.array_equal(a[:, 0], b[:, 0])):
            raise ValueError(f"Unpaired or invalid {name} residuals")
        if name == "pressure":
            result["relative_depth_m"] = (a[:, 0], (a[:, 1]-a[0, 1])/rho_g, (b[:, 1]-b[0, 1])/rho_g)
        else:
            for j, axis in enumerate(("roll", "pitch", "yaw"), 1):
                result[axis + suffix] = (a[:, 0], a[:, j], b[:, j])
    return result


def measure(values):
    return dict(n=len(values), rmse=float(np.sqrt(np.mean(values**2))),
                bias=float(np.mean(values)), abs_p95=float(np.percentile(np.abs(values), 95)))


def summarize(root):
    from tools import blue_horizon_fit as horizon

    def read(file):
        return json.loads((root / file).read_text())

    lock, record = read("freeze.json"), read("result.json")
    fingerprint = hashlib.sha256((root / "freeze.json").read_bytes()).hexdigest()
    name = horizon.choose(lock["training"])
    if name != record["selected"] or name != lock["selected"] or fingerprint != record["freeze_sha256"]:
        raise ValueError("Changed training selection")
    contract = read("contract.json")
    if (lock["contract_sha256"] != horizon.fit.digest(contract)
            or lock["windows_sha256"] != horizon.fit.cal.sha256(root / "training/windows.json")
            or any(horizon.fit.cal.sha256(root / f"{key}.json") != contract["profiles"][key]
                   for key in ("baseline", name))):
        raise ValueError("Training inputs changed")
    replay = horizon.fit.cal.replay
    result = dict(selected=name, freeze_sha256=fingerprint, density_kg_m3=replay.RHO, gravity_m_s2=replay.G,
                  definition="simulation minus measurement", independent=False, runs={})
    for split, trials in (("training", horizon.fit.cal.TRAINING), ("regression", horizon.fit.cal.EVALUATION)):
        folder = root / split
        windows = read(f"{split}/windows.json")
        combined = {}
        for trial, a, b in zip(trials, windows["baseline"], windows[name], strict=True):
            if (a["trial"] != trial or b["trial"] != trial or a["start_s"] != b["start_s"]
                    or a["timestep_s"] != b["timestep_s"]):
                raise ValueError("Unpaired windows")
            values = paired(folder / "baseline/seeded" / trial, folder / name / "seeded" / trial,
                            replay.RHO * replay.G)
            metrics = {key: dict(baseline=measure(x), candidate=measure(y)) for key, (_, x, y) in values.items()}
            for key, (_, x, y) in values.items():
                combined.setdefault(key, []).append([x, y])
            result["runs"][trial] = dict(split=split, start_s=a["start_s"], dt_s=a["timestep_s"],
                                         contacts=[a["contact_steps"], b["contact_steps"]], metrics=metrics)
        stored = lock["training"] if split == "training" else record["metrics"]
        for key, rows in combined.items():
            for profile, arrays in zip(("baseline", name), zip(*rows)):
                actual = measure(np.concatenate(arrays))
                if any(not np.isclose(value, stored[profile][key][stat], atol=1.e-12, rtol=1.e-12)
                       for stat, value in actual.items()):
                    raise ValueError(f"Changed {profile} residuals in {split}/{key}")
    result["regression"] = record["metrics"]
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    print(json.dumps(summarize(parser.parse_args().root), indent=2, allow_nan=False))
