"""Compare device hull wrenches against CPU runtime at prescribed states.

This component diagnostic excludes rigid integration, actuators and SITL. It
checks numerical parity for a few open-loop states, not physical accuracy.
"""

import argparse
from contextlib import redirect_stdout
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import warp as wp

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "uuv_mujoco"))
sys.path.insert(0, str(ROOT))
from physics.warp_vehicle_hull import WarpVehicleHull
from tools.vehicle_trial import load_plant


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, choices=("cpu", "cuda:0"))
    parser.add_argument("--profile", default="bluerov2_cfd")
    parser.add_argument("--acceptance", type=Path, default=ROOT / "docx/validation/ut27-data/numeric-gates.json")
    parser.add_argument("--output", type=Path, required=True, help="New JSON file")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("output already exists")
    if args.device.startswith("cuda") and not wp.is_cuda_available():
        parser.error("CUDA is unavailable")
    limits_raw = args.acceptance.read_bytes()
    limits = json.loads(limits_raw)
    rtol = float(limits["rtol"])
    atol = np.array([limits["atol"]["force_n"]] * 3 + [limits["atol"]["moment_nm"]] * 3)
    with redirect_stdout(sys.stderr):
        _, _, _, setup, _, _ = load_plant(["--headless", "--engine", "mujoco", "--profile", args.profile])
        runtime = setup.physics.underwater_wrench_runtime
        hull = WarpVehicleHull(runtime, np.array([0], dtype=np.int32), args.device)
        reaction = wp.zeros(1, dtype=wp.vec3, device=args.device)
        cases = []
        for z in (-2., -.08, 0., .08, 2.):
            for sign in (-1., 1.):
                data = runtime.data
                data.qpos[:7] = [0.2, -0.4, z, .5, .5, -.5, .5]
                data.qvel[:6] = sign * np.array([.31, -.18, .27, .2, -.4, .3])
                mj.mj_forward(runtime.model, data)
                runtime.apply(runtime.model.opt.timestep)
                expected = data.xfrc_applied[runtime.base_id].copy()
                rot = data.xmat[runtime.base_id].reshape(3, 3)
                v, w = runtime.body_velocity_local()
                pose = wp.array(np.array([[*data.qpos[:3], *data.qpos[4:7], data.qpos[3]]], np.float32),
                                dtype=wp.transform, device=args.device)
                twist = wp.array(np.array([[*(rot @ v), *(rot @ w)]], np.float32),
                                 dtype=wp.spatial_vector, device=args.device)
                forces = wp.zeros(1, dtype=wp.spatial_vector, device=args.device)
                hull.launch(SimpleNamespace(body_q=pose, body_qd=twist, body_f=forces), reaction)
                actual = forces.numpy()[0].astype(float)
                error = np.abs(actual - expected)
                cases.append({"origin_z_m": z, "velocity_sign": sign, "reference": expected.tolist(),
                              "device_wrench": actual.tolist(), "absolute_error": error.tolist(),
                              "wet_fraction": float(hull.fractions.numpy()[0]),
                              "passed": bool(np.all(error <= atol + rtol * np.abs(expected)))})
    report = {"created_utc": datetime.now(timezone.utc).isoformat(),
              "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
              "device": str(hull.device), "profile": args.profile, "cases": cases,
              "acceptance_file": str(args.acceptance.resolve()), "acceptance_sha256": sha256(limits_raw).hexdigest(),
              "rtol": rtol, "force_atol_n": atol[0], "torque_atol_nm": atol[3],
              "passed": all(case["passed"] for case in cases),
              "scope": "Component wrench comparison only. No solver, hardware or closed-loop accuracy claim."}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
