"""Verify sampled hull loads or benchmark resident preallocated Warp batches.

Run numerical checks separately from timing. Timing includes two Python launch
calls and device synchronization, excludes compilation, state uploads, readback,
Newton, SITL and rendering. NumPy is a sequential per-vehicle reference. This is
a kernel experiment, not an integrated physics-loop deadline measurement.
"""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
import warp as wp

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "uuv_mujoco"))
from physics.sim_profile_helpers import build_sim_profile, load_sim_profiles
from physics.warp_hydrodynamics import WarpHydrodynamicsBatch
from sim.physics.distributed_hydrodynamics import DistributedHullHydrodynamics


def fixture(size):
    profiles, _ = load_sim_profiles(ROOT / "tests/fixtures/water_profiles.json")
    model = DistributedHullHydrodynamics.from_profile(build_sim_profile(profiles, "research_pool_distributed"))
    rng = np.random.default_rng(731)
    p = rng.normal(size=(size, 3)); p[:, 2] = np.resize([-3., -.05, .05, 3.], size)
    rotations = []
    for _ in range(size):
        r, _ = np.linalg.qr(rng.normal(size=(3, 3)))
        r[:, 0] *= np.linalg.det(r)
        rotations.append(r)
    state = dict(positions=p, rotations=np.array(rotations), velocities=rng.normal(size=(size, 3)), angular=rng.normal(size=(size, 3)), references=np.zeros((size, 3)), reference_current=np.full((size, 3), .1), currents=np.full((size, model.config.patch_count, 3), .1), surfaces=np.zeros((size, model.config.patch_count)))
    def numpy_run():
        return [model.evaluate(body_position_world_m=p[i], rotation_world_from_body=state["rotations"][i], linear_velocity_world_mps=state["velocities"][i], angular_velocity_world_radps=state["angular"][i], current_world_mps=np.full(3, .1), surface_height_world_m=0.) for i in range(size)]
    return model, state, numpy_run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("numerics", "timing"), default="numerics")
    parser.add_argument("--sizes", type=int, nargs="+", default=[1, 32, 256])
    parser.add_argument("--repeats", type=int, default=100)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.repeats < 1 or any(size < 1 for size in args.sizes):
        parser.error("sizes and repeats must be positive")
    records = []
    for size in args.sizes:
        model, state, numpy_run = fixture(size)
        expected = numpy_run()
        for device in ("cpu", "cuda:0"):
            batch = WarpHydrodynamicsBatch(model.config, size, device)
            batch.assign(**state)
            for _ in range(10):
                batch.launch()
            wp.synchronize_device(batch.device)
            record = dict(device=device, vehicles=size, patches=model.config.patch_count)
            if args.mode == "numerics":
                force_error = np.abs(batch.forces.numpy() - [x.force_world_n for x in expected])
                torque_error = np.abs(batch.torques.numpy() - [x.torque_world_nm for x in expected])
                fraction_error = np.abs(batch.fractions.numpy() - [x.submerged_fractions for x in expected])
                np.testing.assert_allclose(batch.forces.numpy(), [x.force_world_n for x in expected], atol=2e-10, rtol=2e-11)
                np.testing.assert_allclose(batch.torques.numpy(), [x.torque_world_nm for x in expected], atol=2e-10, rtol=2e-11)
                record.update(max_force_error_n=float(force_error.max()), max_torque_error_nm=float(torque_error.max()), max_fraction_error=float(fraction_error.max()))
            else:
                samples = []
                for _ in range(args.repeats):
                    start = time.perf_counter_ns()
                    batch.launch()
                    wp.synchronize_device(batch.device)
                    samples.append((time.perf_counter_ns() - start) / 1e6)
                record.update(repeats=args.repeats, p50_ms=float(np.percentile(samples, 50)), p95_ms=float(np.percentile(samples, 95)), p99_ms=float(np.percentile(samples, 99)), samples_ms=samples)
            records.append(record)
        if args.mode == "timing":
            samples = []
            for _ in range(min(args.repeats, 20)):
                start = time.perf_counter_ns()
                numpy_run()
                samples.append((time.perf_counter_ns() - start) / 1e6)
            records.append(dict(device="numpy-sequential", vehicles=size, patches=model.config.patch_count, repeats=len(samples), p50_ms=float(np.percentile(samples, 50)), p95_ms=float(np.percentile(samples, 95)), p99_ms=float(np.percentile(samples, 99)), samples_ms=samples))
    result = dict(mode=args.mode, seed=731, profile="tests/fixtures/water_profiles.json:research_pool_distributed", warp=wp.__version__, numpy=np.__version__, dtype="float64", scope="resident hull kernels; excludes upload, readback, solver and network", records=records)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({**result, "records": [{k: v for k, v in x.items() if k != "samples_ms"} for x in records]}, indent=2))


if __name__ == "__main__":
    main()
