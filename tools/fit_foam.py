"""Translation-only CFD calibration. Fit two speeds, check a third and a second grid."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import numpy as np
from scipy.optimize import nnls


def _case(path, axis, speed):
    meta = json.loads((path/"input.json").read_text())
    if meta["axis"] != axis or meta["speed"] != speed:
        raise ValueError("Mismatched flow axis/speed")
    raw = (path/"postProcessing/drag/0/force.dat").read_bytes()
    forces = np.loadtxt(raw.decode().replace("(", "").replace(")", "").splitlines())
    log = (path/"run.log").read_text()
    if (not log.rstrip().removesuffix("Finalising parallel run").rstrip().endswith("End")
            or len(forces) != meta["steps"]
            or not np.array_equal(forces[:, 0], np.arange(1, meta["steps"]+1))
            or not np.isfinite(forces).all() or len(forces) < 100):
        raise ValueError(f"Incomplete force history in {path}")
    f = forces[:, axis+1] * np.sign(speed)
    mean = f[-50:].mean()
    spread = f[-50:].std()/abs(mean)
    drift = abs(mean-f[-100:-50].mean())/abs(mean)
    continuity = float(re.findall(r"sum local = ([^,]+)", log)[-1])
    residuals = {key: float(value) for key, value in
                 re.findall(r"Solving for (\w+), Initial residual = ([^,]+)", log)}
    if (mean <= 0 or not residuals or spread > .02 or drift > .03 or not 0 <= continuity < 1.e-5
            or not all(np.isfinite(list(residuals.values())))):
        raise ValueError(f"Unsteady screening case {path}: {mean} {spread} {drift} {continuity}")
    check = path/"check.log"
    if meta.get("geometry_sha256") and not check.exists():
        raise ValueError(f"Missing checkMesh report in {path}")
    if check.exists() and "Mesh OK." not in check.read_text():
        raise ValueError(f"Mesh quality failed in {path}")
    return dict(geometry_sha256=meta.get("geometry_sha256"), pressure=meta.get("pressure", "PCG"),
                refinement_region=meta.get("refinement_region"),
                refinement=meta.get("refinement"),
                reference_pitch_m=meta.get("reference_pitch_m"),
                speed_m_s=speed, mean_N=mean, rel_std=spread, rel_drift=drift,
                continuity=continuity, residuals=residuals, cells=meta["cells"],
                h_m=meta["h_m"], force_sha256=hashlib.sha256(raw).hexdigest())


def fit_cases(fine, coarse):
    """Return nonnegative linear and quadratic axis drag with held-speed residuals."""
    summary = {}
    for i, axis in enumerate(("surge", "sway", "heave")):
        rows = [_case(fine/f"{i}_{v:g}", i, v) for v in (.25, .5, .75)]
        ref = _case(coarse/f"{i}_0.5", i, .5)
        if not all(c["h_m"] == rows[0]["h_m"] < ref["h_m"] for c in rows):
            raise ValueError("Expected independent grid pitches")
        v = np.array([.25, .75])
        coeffs, norm = nnls(np.column_stack([v, v*v]), [rows[0]["mean_N"], rows[2]["mean_N"]])
        estimate = float(coeffs @ [.5, .25])
        held = rows[1]["mean_N"]
        summary[axis] = dict(fine=rows, coarse=ref, linear_Ns_m=coeffs[0], quadratic_Ns2_m2=coeffs[1],
                             fit_l2_N=norm, held_error_N=estimate-held,
                             grid_relative_delta=(ref["mean_N"]-held)/held)
    return summary


def grid_study(paths, axis=0, speed=.5):
    """Compare three or more frozen-geometry grids without assuming asymptotic order."""
    if len(paths) < 3:
        raise ValueError("At least three grids are required")
    rows = [_case(path, axis, speed) for path in paths]
    rows.sort(key=lambda row: row["h_m"], reverse=True)
    identities = {row["geometry_sha256"] for row in rows}
    if None in identities or len(identities) != 1:
        raise ValueError("Frozen geometry hashes must match across every grid")
    if len({row.get("refinement_region") for row in rows}) != 1:
        raise ValueError("Mixed grid refinement strategies")
    if len({row.get("pressure") for row in rows}) != 1:
        raise ValueError("Mixed pressure solvers")
    h = np.array([row["h_m"] for row in rows])
    if not np.all(np.diff(h) < 0):
        raise ValueError("Grids must have distinct, decreasing pitches")
    forces = np.array([row["mean_N"] for row in rows])
    delta = np.diff(forces)
    monotone = bool(np.all(delta > 0) or np.all(delta < 0))
    result = dict(cases=rows, monotone=monotone,
                  finest_relative_delta=float(abs(delta[-1])/forces[-1]),
                  accepted=False,
                  limitation="Frozen voxel proxy only; domain, wall treatment and CAD fidelity unqualified.")
    # A small grid difference alone does not establish an asymptotic convergence range.
    result["status"] = "monotone_screening_only" if monotone else "nonmonotone_or_flat"
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fine", type=Path)
    parser.add_argument("coarse", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--profiles-out", type=Path, help="Write a standalone --profile-file for the simulator")
    args = parser.parse_args()
    summary = fit_cases(args.fine, args.coarse)
    h = 1000*summary["surge"]["fine"][0]["h_m"]
    profile = dict(extends="bluerov2_standard",
                   profile_note=f"Experimental OpenFOAM bare hull, {h:g} mm grid, positive translation only. No bag fit.",
                   linear_damping_linear=[v["linear_Ns_m"] for v in summary.values()],
                   quadratic_damping_linear=[v["quadratic_Ns2_m2"] for v in summary.values()])
    args.out.write_text(json.dumps(dict(profile=profile, axes=summary), indent=2, allow_nan=False)+"\n")
    if args.profiles_out:
        source = Path(__file__).resolve().parents[1]/"uuv_mujoco/config/sim_profiles_bluerov2.json"
        profiles = json.loads(source.read_text())
        profiles["bluerov2_cfd"] = profile
        with args.profiles_out.open("x") as dest:
            json.dump(profiles, dest, indent=2, allow_nan=False)
    print(profile)
