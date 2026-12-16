"""Run one unpaced, sensor-free Standard6 plant replay or score matched trajectories."""

from __future__ import annotations

import argparse
from contextlib import redirect_stdout
from datetime import datetime, timezone
from hashlib import sha256
from importlib.metadata import version
import json
import math
import os
from pathlib import Path
import resource
import subprocess
import sys
import time
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PLANT = ROOT / "uuv_mujoco"
DT = .0005
PERIOD = 20  # 100 Hz final ESC commands at the station's 2 kHz physics rate.
SCENARIOS = ("rest", "decay", "cycle", "partial", "entry", "floor")
FIELDS = ("time_s", "x_m", "y_m", "z_m", "qw", "qx", "qy", "qz",
          "vx_mps", "vy_mps", "vz_mps", "wx_rad_s", "wy_rad_s", "wz_rad_s",
          "contact_count", "kinetic_j")


def git(*args):
    return subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def scene_digest(sim_profile):
    """Include the generated contacts and input meshes when comparing CAD trials."""
    scene = PLANT / "scenes/bluerov2_research_pool_scene.xml"
    if sim_profile.get("displacement_source") != "bluerov2_cad":
        return digest(scene)
    from sim.physics.blue_collision import ASSETS, resolve_cad_scene

    body = Path(resolve_cad_scene(scene, cad_body=sim_profile.get("cad_body"))).parent / "bluerov2/vehicle_body.xml"
    files = [scene, body, ASSETS / "body_material_01.obj", ASSETS / "body_material_15.obj",
             PLANT / "sim/physics/blue_displacement.py"]
    return sha256("".join(map(digest, files)).encode()).hexdigest()


PWM_HEADER = ",".join(f"pwm{i}_us" for i in range(1, 7))


def recorded_pwm(path, updates):
    """Load one final six-channel ESC command per 10 ms, without rescaling or interpolation."""
    with path.open(encoding="utf-8") as stream:
        if stream.readline().strip() != PWM_HEADER:
            raise ValueError("Expected six ordered PWM columns in microseconds")
        rows = np.loadtxt(stream, delimiter=",", ndmin=2, comments=None)
    if (rows.shape != (updates, 6) or not np.isfinite(rows).all() or not (rows == np.rint(rows)).all()
            or np.any((rows < 1100) | (rows > 1900))):
        raise ValueError("Expected complete 100 Hz PWM inputs in the range 1100 to 1900 us")
    return rows.astype(int)


def waveform(scenario, updates):
    """Balanced cyclic PWM on four axes. No throttle change coincides with warmup reset."""
    if scenario not in SCENARIOS or updates < 1:
        raise ValueError("Invalid scenario or duration")
    pwm = np.full((updates, 6), 1500, dtype=int)
    if scenario == "cycle":
        # The replay input already includes the first two ESC reversals.
        directions = np.array([[1, 1, 1, 1, 0, 0], [1, -1, -1, 1, 0, 0],
                               [0, 0, 0, 0, -1, -1], [1, -1, 1, -1, 0, 0]])
        for i in range(updates):
            axis, slot = divmod(i, 100)
            pwm[i] += directions[axis % 4] * (55 if slot < 35 else -55 if slot < 70 else 0)
    return pwm


def timing(cost_ns):
    ms = np.asarray(cost_ns, dtype=float) * 1e-6
    if not len(ms) or not np.isfinite(ms).all() or np.min(ms) <= 0:
        raise ValueError("Incomplete step durations")
    q = np.percentile(ms, [50, 95, 99, 99.9, 100])
    return dict(zip(("p50_ms", "p95_ms", "p99_ms", "p99_9_ms", "max_ms"), map(float, q)),
                samples=len(ms), mean_ms=float(ms.mean()), compute_steps_s=float(1000 / ms.mean()),
                compute_rtf=float(DT * 1000 / ms.mean()), over_budget_pct=float(100 * np.mean(ms > DT * 1000)),
                late_finish_pct=None)


def runtime_options(scenario):
    depth = {"partial": .015, "entry": -.17, "floor": 4.84}.get(scenario, 2.)
    rpy = [.2, -.15, .1] if scenario in ("partial", "decay") else [0., 0., 0.]
    v = [.35, -.2, .1] if scenario == "decay" else [0., 0., -.35 if scenario == "floor" else 0.]
    w = [.3, -.2, -.12] if scenario == "decay" else [0., 0., 0.]
    return ["--initial-depth-m", str(depth), "--initial-rpy-rad", *map(str, rpy),
            "--hold-initial-depth-until-release", "--release-linear-velocity-body", *map(str, v),
            "--release-angular-velocity-body", *map(str, w)]


def load_plant(options):
    environment = dict(UUV_RUN_MODE="plant_replay", ROS2_UUV_ALLOW_RCOUT_PLANT_OVERRIDE="1",
                      ROS2_UUV_SITL_ALLOW_DIRECT_CMD="0", UUV_STARTUP_ALIGNMENT_HOLD="0",
                      UUV_MJ_THRUSTER_DEBUG_CSV="", UUV_REAL_START_SEED_THRUSTER_STATE="0",
                      UUV_MUJOCO_STEP_STATS="0")
    sys.path.insert(0, str(PLANT))
    sys.path.insert(0, str(PLANT / "real2sim"))
    from replay_recorded_pwm_plant import create_runtime
    import run_uuv_mujoco as runner
    args = runner.build_parser().parse_args(options)
    if args.sitl or args.ros2:
        raise ValueError("A physics trial cannot drive an external link")
    with patch.dict(os.environ, environment):
        return create_runtime(args)


def run(out, engine, scenario, seconds, warmup, profile, extra=(), *, profile_file=None, pwm_csv=None):
    """Drive each solver through the production replay contract with the same PWM schedule."""
    if not math.isfinite(warmup) or not 0 <= warmup < seconds or seconds < 1:
        raise ValueError("Invalid interval")
    n, skip = round(seconds / DT), round(warmup / DT)
    if skip >= n or not math.isclose(skip * DT, warmup, abs_tol=1e-10):
        raise ValueError("Warmup must align to a physics tick")
    if pwm_csv is None:
        commands = waveform(scenario, n // PERIOD)
    else:
        if scenario != "cycle" or n % PERIOD:
            raise ValueError("Recorded PWM requires the default cycle setup and complete 10 ms intervals")
        commands = recorded_pwm(pwm_csv, n // PERIOD)
        scenario = "recorded"
    out.mkdir(parents=True, exist_ok=False)
    options = ["--headless", "--engine", engine, "--profile", profile, "--thruster-loop-hz", "100",
               *runtime_options(scenario), *extra]
    config = PLANT / "config/sim_profiles_bluerov2.json"
    if profile_file is not None:
        config = Path(profile_file).resolve(strict=True)
        options.extend(["--profile-file", str(config)])
    start = time.monotonic()
    with (out / "setup.log").open("w") as log, redirect_stdout(log):
        _, initial, _, setup, steps, loaded = load_plant(options)
        m, d = initial.model, initial.data
        plant = setup.physics.sitl_servo_runtime
        plant.on_packet([1500] * 6)
        if not initial.initial_depth_runtime.release("offline verification"):
            raise RuntimeError("Could not release the plant")
    if m.opt.timestep != DT or m.nu != 6 or len(plant.raw_map) != 6:
        raise ValueError("Unmatched timestep or wiring")
    created = time.monotonic()
    origin = d.time
    state = np.empty((n, len(FIELDS)))
    forces = np.empty((n, 12))
    elapsed = np.empty(n, dtype=np.int64)
    initial_pose = d.qpos[:7].copy()
    initial_twist = d.qvel[:6].copy()
    # Report rigid-body kinetic energy only, using the inertia of the free root.
    mass = float(m.body_mass[1])
    com = m.body_ipos[1].copy()
    inertia = m.body_inertia[1].copy()
    if not np.allclose(m.body_iquat[1], [1., 0., 0., 0.]):
        raise ValueError("Kinetic-energy audit requires aligned principal axes")
    for i in range(n):
        if i == skip:
            wall_start = time.monotonic()
            cpu_start = time.process_time()
        if i % PERIOD == 0:
            plant.on_packet(commands[i // PERIOD].tolist())
        plant.last_wall["value"] = time.monotonic()
        t = time.perf_counter_ns()
        steps.run_step(False, publish_ros=False)
        elapsed[i] = time.perf_counter_ns() - t
        state[i, 0] = d.time - origin
        state[i, 1:8] = d.qpos[:7]
        state[i, 8:14] = d.qvel[:6]
        state[i, 14] = d.ncon
        forces[i, :6] = d.xfrc_applied[1]
        forces[i, 6:] = d.ctrl
    wall = time.monotonic() - wall_start
    cpu = time.process_time() - cpu_start
    np.testing.assert_allclose(state[:, 0], DT * np.arange(1, n+1), rtol=0, atol=1e-8)
    q = state[:, 4:8]
    np.testing.assert_allclose(np.linalg.norm(q, axis=1), 1., rtol=0, atol=1e-5)
    w = state[:, 11:14]
    # Rotate omega_body cross COM_offset into world before adding origin velocity.
    arm_velocity = np.cross(w, com)
    u = 2. * np.cross(q[:, 1:], arm_velocity)
    v = state[:, 8:11] + arm_velocity + q[:, :1] * u + np.cross(q[:, 1:], u)
    state[:, 15] = .5 * (mass * (v * v).sum(1) + (inertia * w * w).sum(1))
    if not np.isfinite(state).all() or not np.isfinite(forces).all():
        raise ValueError("Invalid vehicle state")
    np.savez(out / "trace.npz", state=state, external_and_ctrl=forces, pwm=commands, step_ns=elapsed)
    np.savetxt(out / "trajectory.csv", state[PERIOD-1::PERIOD], delimiter=",", header=",".join(FIELDS), comments="")
    np.savetxt(out / "commands.csv", commands, delimiter=",", fmt="%d",
               header=PWM_HEADER, comments="")
    driver = steps.step_runtime.mujoco
    stats = dict(created_utc=datetime.now(timezone.utc).isoformat(), revision=git("rev-parse", "HEAD"),
                 working_tree=git("status", "--short"), engine=engine, scenario=scenario,
                 fluid_mode=("cuda" if getattr(driver, "resident_cuda", False)
                             else os.environ.get("UUV_FLUID_MODE", "legacy")),
                 versions={k: version(k) for k in ("mujoco", "newton", "warp-lang", "mujoco-warp")},
                 profile=profile, arguments=options, dt_s=DT, n=n, warmup_s=warmup, repeats=1,
                 setup_s=created-start, warmup_wall_s=wall_start-created, measured_loop_s=wall,
                 end_to_end_steps_s=(n-skip)/wall, cpu_pct=100*cpu/wall,
                 peak_process_rss_mib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024,
                 contact_steps=int(np.count_nonzero(state[:, 14])), initial_pose=initial_pose.tolist(),
                 initial_twist=initial_twist.tolist(), actuator_order=[m.actuator(i).name for i in range(m.nu)],
                 wiring=plant.mapping_label(), control_fast_path=getattr(getattr(driver, "solver", None), "_direct", None) is not None,
                 input_sha256=digest(out / "commands.csv"), trace_sha256=digest(out / "trace.npz"),
                 profile_sha256=digest(config),
                 root_mass_kg=mass, root_com_m=com.tolist(), root_inertia_kg_m2=inertia.tolist(),
                 added_mass_diag=setup.physics.underwater_wrench_runtime.hydrodynamics.added_mass_diag.tolist(),
                 scene_sha256=scene_digest(loaded.sim_profile),
                 measured=timing(elapsed[skip:]), scope="One vehicle, physics step with raw servo conversion. No sensors, FCU, wall pacing or renderer. Loop time also includes command insertion and trace capture. Root kinetic energy excludes visual rotors.")
    if getattr(driver, "resident_cuda", False):
        stats.update(device=str(driver.plant.device), cuda_graph=driver.graph,
                     gpu_name=driver.plant.device.name, graphs=len(driver.plant.graphs),
                     input_bytes=driver.upload_bytes, readback_bytes=driver.plant.steps*driver.plant.view.nbytes,
                     stream_wait_s=driver.sync_s)
    else:
        stats.update(device="cpu", cuda_graph=False)
    (out / "metrics.json").write_text(json.dumps(stats, indent=2, allow_nan=False) + "\n")
    return stats


def errors(a, b):
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != len(FIELDS) or not len(a):
        raise ValueError("Unpaired states")
    if not (np.isfinite(a).all() and np.isfinite(b).all()) or not np.allclose(a[:, 0], b[:, 0], rtol=0, atol=1e-8):
        raise ValueError("Invalid or misaligned states")
    delta = b - a

    def rms(x):
        return float(np.sqrt(np.sum(x ** 2) / len(x)))

    def normalize(q):
        lengths = np.linalg.norm(q, axis=1)
        if not np.allclose(lengths, 1., atol=1e-5, rtol=0):
            raise ValueError("Invalid attitude")
        return q / lengths[:, None]

    dot = (normalize(a[:, 4:8]) * normalize(b[:, 4:8])).sum(axis=1)
    return dict(position_m=rms(delta[:, 1:4]), depth_m=rms(delta[:, 3]),
                attitude_rad=rms(2 * np.arccos(np.minimum(1., abs(dot)))),
                velocity_mps=rms(delta[:, 8:11]), angular_rate_rad_s=rms(delta[:, 11:14]),
                kinetic_j=rms(delta[:, 15]), contact_mismatches=int(np.sum((a[:, 14] > 0) != (b[:, 14] > 0))))


def compare(reference, other, output, thresholds):
    def read(folder):
        stats = json.loads((folder / "metrics.json").read_text())
        if stats["trace_sha256"] != digest(folder / "trace.npz"):
            raise ValueError("Trace hash mismatch")
        return stats, np.load(folder / "trace.npz", allow_pickle=False)

    left, a = read(reference)
    right, b = read(other)
    for key in ("scenario", "profile", "n", "dt_s", "input_sha256", "profile_sha256", "scene_sha256",
                "initial_pose", "initial_twist", "actuator_order", "wiring"):
        if left[key] != right[key]:
            raise ValueError(f"Different {key}")
    if left.get("added_mass_diag") != right.get("added_mass_diag"):
        raise ValueError("Different effective added inertia")
    for key in ("root_mass_kg", "root_com_m", "root_inertia_kg_m2"):
        if key in left and key in right and left[key] != right[key]:
            raise ValueError(f"Different {key}")
    np.testing.assert_array_equal(a["pwm"], b["pwm"])
    x, y = a["state"], b["state"]
    if x.shape[0] != left["n"] or y.shape[0] != right["n"]:
        raise ValueError("Incomplete trajectory")
    limits = json.loads(thresholds.read_text())["smooth_open_water"]
    records = []
    horizons = {1, 3, 5, 10, 60}
    if left["scenario"] == "recorded":
        horizons.add(len(x) * DT)
    for horizon in sorted(horizons):
        n = round(horizon / DT)
        if n > len(x):
            continue
        row = errors(x[:n], y[:n])
        smooth = left["scenario"] in ("rest", "decay", "cycle") and not np.any(x[:n, 14]) and not np.any(y[:n, 14])
        gates = limits["absolute_rmse_60_s" if horizon == 60 else "absolute_rmse_1_to_10_s"]
        row.update(seconds=horizon, smooth=smooth, passes=all(row[k] <= v for k, v in gates.items()) if smooth else None)
        records.append(row)
    if not records:
        raise ValueError("No complete horizons")
    report = dict(reference=left, candidate=right, thresholds_sha256=digest(thresholds), horizons=records)
    with output.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")
    return records


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    modes = cli.add_subparsers(dest="action", required=True)
    trial = modes.add_parser("run")
    trial.add_argument("output", type=Path)
    trial.add_argument("--engine", choices=("mujoco", "newton-mujoco"), required=True)
    trial.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    trial.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=None)
    trial.add_argument("--seconds", type=int, default=10)
    trial.add_argument("--warmup", type=float, default=.5)
    trial.add_argument("--scenario", choices=SCENARIOS, default="cycle")
    trial.add_argument("--profile", default="bluerov2_cfd")
    trial.add_argument("--profile-file", type=Path)
    trial.add_argument("--pwm-csv", type=Path, help="Replay a complete 100 Hz commands.csv in final ESC order")
    score = modes.add_parser("compare")
    for name in ("reference", "candidate", "output", "thresholds"):
        score.add_argument(name, type=Path)
    args = cli.parse_args()
    if args.action == "run":
        extra = ["--device", args.device]
        if args.cuda_graph is not None:
            extra.append("--cuda-graph" if args.cuda_graph else "--no-cuda-graph")
        print(run(args.output, args.engine, args.scenario, args.seconds, args.warmup, args.profile, extra,
                  profile_file=args.profile_file, pwm_csv=args.pwm_csv)["measured"])
    else:
        records = compare(args.reference, args.candidate, args.output, args.thresholds)
        print(records)
        if any(r["passes"] is False for r in records):
            raise SystemExit("Numerical gate missed")


if __name__ == "__main__":
    main()
