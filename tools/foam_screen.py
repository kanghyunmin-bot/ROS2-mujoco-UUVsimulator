"""Screen both flow signs or compare frozen meshes. Never edit a deployed profile."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import nnls

from tools.fit_foam import _case, grid_study


def signed_screen(folder):
    """Fit v and v|v| at 0.25 and 0.75 m/s, reserving 0.5 m/s on every axis."""
    sets, axes, profile = set(), {}, {}
    for sign in (-1, 1):
        # A fixed vehicle in a positive flow has negative vehicle-relative speed.
        direction = "positive" if sign < 0 else "negative"
        fits = axes[direction] = {}
        for i, name in enumerate(("surge", "sway", "heave")):
            speeds = [.25, .5, .75]
            rows = [_case(folder/f"{i}_{sign*v:g}", i, sign*v) for v in speeds]
            for row in rows:
                if not row["geometry_sha256"]:
                    raise ValueError("Missing frozen geometry hash")
                sets.add((row["geometry_sha256"], row["h_m"], row["cells"], row["pressure"]))
            coeffs, residual = nnls(np.array([[v, v*v] for v in speeds[::2]]),
                                    np.array([r["mean_N"] for r in rows[::2]]))
            force = float(coeffs @ [.5, .25])
            fits[name] = dict(flow_sign=sign, linear_Ns_m=coeffs[0], quadratic_Ns2_m2=coeffs[1],
                              fit_residual_N=residual, reserved_error_N=force-rows[1]["mean_N"], cases=rows)
        linear, quadratic = (("linear_damping_linear", "quadratic_damping_linear") if sign < 0 else
                             ("negative_velocity_linear_damping", "negative_velocity_quadratic_damping"))
        profile[linear] = [v["linear_Ns_m"] for v in fits.values()]
        profile[quadratic] = [v["quadratic_Ns2_m2"] for v in fits.values()]
    if len(sets) != 1:
        raise ValueError("Mixed geometry, resolution or solver in signed force study")
    return dict(by_vehicle_relative_velocity=axes, replacement=profile, accepted=False,
                scope="Stationary voxel proxy in signed flow. Translation only. Unqualified for deployment.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument("--grid", nargs="+", type=Path)
    source.add_argument("--signed", type=Path)
    p.add_argument("--baseline", type=Path, help="Frozen standard replay file with offline_candidate")
    p.add_argument("--candidate", type=Path, help="New, unvalidated offline replay file")
    args = p.parse_args()
    if bool(args.baseline) != bool(args.candidate) or (args.baseline and not args.signed):
        p.error("Use --baseline and --candidate together with --signed")
    result = grid_study(args.grid) if args.grid else signed_screen(args.signed)
    if args.baseline:
        profile = json.loads(args.baseline.read_text())["offline_candidate"]
        if any(k in profile for k in ("linear_damping_diag", "quadratic_damping_diag")):
            raise ValueError("Use a baseline with separate translation and rotation coefficients")
        profile.update(result["replacement"])
        profile["profile_note"] = "Offline signed OpenFOAM screening candidate, unvalidated voxel proxy."
        with args.candidate.open("x") as f:
            json.dump({"offline_candidate": profile}, f, indent=2, allow_nan=False)
    with args.output.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    main()
