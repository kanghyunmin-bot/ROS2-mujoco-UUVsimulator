"""Compare repeated CAD batches, and isolate a reset against independent controls."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def compare(control, other, *, fresh=None):
    """Check all pose and velocity components, six motors and exact input targets."""
    def load(folder):
        meta = json.loads((folder / "result.json").read_text())
        with (folder / "worlds.csv").open(newline="") as src:
            rows = list(csv.DictReader(src))
        if (meta["profile"] != "bluerov2_cad" or len(rows) != meta["worlds"]
                or len(meta["contact_points"]) != len(rows) or any(meta["contact_points"])):
            raise ValueError("Expected complete free-water CAD results")
        return meta, rows

    a, original = load(control)
    b, measured = load(other)
    keys = ("profile_sha256", "scene_sha256", "commit", "worlds", "seed",
            "physics_dt_s", "motor_update_ticks", "motor_dt_s", "current_spread_mps", "versions")
    if any(a[k] != b[k] for k in (*keys, "command_sha256", "steps")) or a.get("reset_world") is not None:
        raise ValueError("Mismatched controls")
    reset = b.get("reset_world")
    if (fresh is not None) != (reset is not None):
        raise ValueError("A reset needs a fresh reference for the remaining duration")
    if reset is not None:
        ref, peers = load(fresh)
        if (not 0 < reset < len(measured) or any(a[k] != ref[k] for k in keys)
                or ref.get("reset_world") is not None or ref["steps"] != b["steps"] - b["reset_step"]):
            raise ValueError("Invalid fresh control")
        original[reset] = peers[reset]
    fields = ["x_m", "y_m", "z_m", "qx", "qy", "qz", "qw", "vx_mps", "vy_mps", "vz_mps",
              "wx_rad_s", "wy_rad_s", "wz_rad_s"]
    results = []
    for index, (x, y) in enumerate(zip(original, measured, strict=True)):
        if (int(x["world"]) != index or any(x[k] != y[k] for k in
                ["world", "seed", "ticks", "voltage_v", "current_x_mps", "current_y_mps", "current_z_mps"]
                + [f"target_{i}" for i in range(6)])):
            raise ValueError("Unmatched world, input or time")
        def error(names):
            values = np.array([[float(row[k]) for k in names] for row in (x, y)])
            if not np.isfinite(values).all():
                raise ValueError("Nonfinite endpoint")
            return float(np.max(np.abs(values[0] - values[1])))
        pose, twist = error(fields[:7]), error(fields[7:])
        rpm = error([f"rpm_{i}" for i in range(6)])
        force = error([f"force_{i}_n" for i in range(6)])
        results.append(dict(world=index, reset=index == reset, pose_max=pose, twist_max=twist,
                            rpm_max=rpm, force_max_n=force, exact_fields=x == y,
                            within_limits=max(pose, twist) <= 1.e-6 and rpm <= 1.e-4 and force <= .002))
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("control", type=Path)
    parser.add_argument("other", type=Path)
    parser.add_argument("--fresh", type=Path)
    print(json.dumps(compare(**vars(parser.parse_args())), indent=2, allow_nan=False))
