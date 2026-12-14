"""Audit common-load integration traces. Report numerical differences only."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compare(base, other, count, dt):
    for x in (base, other):
        if x.shape != (count, 14) or not np.isfinite(x).all():
            raise ValueError("Trace has missing, extra or invalid samples")
        np.testing.assert_allclose(x[:, 0], dt*np.arange(1, count+1), atol=1.e-7, rtol=0.)
        np.testing.assert_allclose(np.linalg.norm(x[:, 4:8], axis=1), 1., atol=1.e-5, rtol=0.)
    def rms(x):
        return float(np.sqrt(np.sum(np.square(x))/count))
    def normalize(q):
        return q / np.linalg.norm(q, axis=1, keepdims=True)
    dot = np.sum(normalize(base[:, 4:8])*normalize(other[:, 4:8]), axis=1)
    angle = 2.*np.arccos(np.minimum(1., np.abs(dot)))
    e = other-base
    return dict(com_position_m=rms(e[:, 1:4]), attitude_rad=rms(angle), vertical_m=rms(e[:, 3]),
                com_velocity_mps=rms(e[:, 8:11]), angular_velocity_rad_s=rms(e[:, 11:14]),
                endpoint_distance_m=float(np.linalg.norm(e[-1, 1:4])),
                first_velocity_error_mps=float(np.linalg.norm(e[0, 8:11])))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("traces", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    folder = args.folder
    m = json.loads((folder/"manifest.json").read_bytes())
    if digest(folder/"loads.txt") != m["loads_sha256"] or digest(folder/"native.txt") != m["native_sha256"]:
        raise ValueError("Reference hashes changed")
    baseline = np.loadtxt(folder/"native.txt")
    result = dict(input=m, rmse_against_native_proxy={})
    for path in args.traces:
        if path.stem in result["rmse_against_native_proxy"]:
            raise ValueError("Repeated trial name")
        row = compare(baseline, np.loadtxt(path), m["steps"], m["dt_s"])
        row.update(sha256=digest(path))
        result["rmse_against_native_proxy"][path.stem] = row
        print(path.stem, row)
    with args.out.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
