"""Serial native MuJoCo reference for independent GPU vehicle worlds.

The physical model is evaluated per world using the existing CPU actuator and
underwater wrench runtime. The shared Warp CPU command kernel generates exactly
the same seeded actuator-index inputs as the GPU experiment.
"""
from __future__ import annotations

import argparse
from contextlib import redirect_stdout
import csv
from datetime import datetime, timezone
from importlib.metadata import version
import json
from pathlib import Path
import subprocess
import sys
import time

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "uuv_mujoco"))
from tools.vehicle_trial import load_plant, runtime_options  # noqa: E402
from tools.vehicle_worlds import PROFILES, input_identity, seeded_inputs  # noqa: E402


def world_currents(worlds, seed, spread):
    """Match the GPU tool's seeded per-world uniform current perturbations."""
    rng = np.random.default_rng(seed)
    return rng.uniform(-spread, spread, (worlds, 3)).astype(np.float32)


def integration_tick(model, data, hydro):
    hydro.apply(float(model.opt.timestep))
    mujoco.mj_step(model, data)
    # Match the production native step's refreshed query state.
    mujoco.mj_fwdPosition(model, data)
    mujoco.mj_fwdVelocity(model, data)


def cpu_world(commands, current, steps, setup_log, profile=PROFILES[0]):
    """Run a complete single world without transport, rendering or sensors."""
    with redirect_stdout(setup_log):
        _, initial, _, setup, _, _ = load_plant([
            "--engine", "mujoco", "--headless", "--profile", profile,
            "--thruster-loop-hz", "100", *runtime_options("cycle")])
    model, data = initial.model, initial.data
    physics = setup.physics
    actuator = physics.thruster_actuator_runtime
    hydro = physics.underwater_wrench_runtime
    if (model.nu != 6 or model.nq != 13 or model.nv != 12 or model.opt.timestep != .0005
            or model.opt.density != 0 or model.opt.viscosity != 0):
        raise ValueError("Expected the Standard6 CPU scene, disabled built-in fluid and a 0.5 ms timestep")
    current_config = hydro.hydrodynamics.current_field_runtime.field.config
    if current_config.active:
        raise ValueError("Spatial current field is outside the matching contract")
    base = int(hydro.base_id)
    order = sorted(actuator.actuator_ids, key=actuator.actuator_ids.get)
    if [actuator.actuator_ids[name] for name in order] != list(range(model.nu)):
        raise ValueError("Unexpected actuator order")
    mujoco.mj_forward(model, data)
    # CUDA batch warmup uses two motor-not-due steps from the scene state.
    for _ in range(2):
        integration_tick(model, data, hydro)
    data.time = 0.
    # GPU applies seeded current offsets after the neutral warmup.
    current_config.base_velocity_world_mps[:] += current
    base_current = current_config.base_velocity_world_mps.copy()
    actuator.current_velocity_sampler = lambda position, timestamp: base_current
    started = time.perf_counter()
    contact_points = 0
    for tick in range(steps):
        if tick % 20 == 0:
            for name, value in zip(order, commands[tick // 20], strict=True):
                actuator.target[name] = float(value)
            actuator.update_forces(.01, base_id=base)
        integration_tick(model, data, hydro)
        if profile == "bluerov2_cad":
            contact_points += int(data.ncon)
    elapsed = time.perf_counter() - started
    if not np.isclose(data.time, steps * model.opt.timestep, atol=1.e-9, rtol=0.):
        raise RuntimeError("CPU simulation time did not advance by the requested number of steps")
    rotation = data.xmat[base].reshape(3, 3)
    angular_world = rotation @ data.qvel[3:6]
    com_velocity = data.qvel[:3] + np.cross(angular_world, rotation @ model.body_ipos[base])
    quaternion = data.xquat[base][[1, 2, 3, 0]].copy()
    rpm = np.array([actuator.rotor_rpm[name] for name in order])
    force = np.array([actuator.force_cmd[name] for name in order])
    target = np.array([actuator.target[name] for name in order])
    result = dict(position=data.xpos[base].copy(), quaternion=quaternion,
                  velocity=com_velocity, angular_velocity=angular_world,
                  rpm=rpm, force=force, target=target, current=base_current,
                  voltage=float(actuator.perf_cfg["selected_voltage"]),
                  contact_count=int(data.ncon), ticks=steps)
    if any(not np.isfinite(value).all() for value in (result["position"], quaternion, com_velocity,
                                                       angular_world, rpm, force, target)):
        raise RuntimeError("CPU reference produced a nonfinite state")
    result.update(contact_points=contact_points, wall_with_endpoint_s=time.perf_counter()-started)
    return result, elapsed


def compare_worlds(cpu_rows, gpu_dir, expected_metadata):
    """Compare final endpoints, keeping unsupported quantities explicitly absent."""
    metadata = json.loads((gpu_dir / "result.json").read_text())
    for key, expected in expected_metadata.items():
        if metadata.get(key) != expected:
            raise ValueError(f"GPU comparison mismatch in {key}")
    if metadata.get("reset_world") is not None:
        raise ValueError("CPU reference does not support GPU runs with a world reset")
    with (gpu_dir / "worlds.csv").open(newline="") as file:
        gpu_rows = list(csv.DictReader(file))
    if len(gpu_rows) != len(cpu_rows):
        raise ValueError("GPU and CPU world counts differ")
    results = []
    for world, (cpu, gpu) in enumerate(zip(cpu_rows, gpu_rows, strict=True)):
        if int(gpu["world"]) != world or int(gpu["seed"]) != cpu["seed"] or int(gpu["ticks"]) != cpu["ticks"]:
            raise ValueError("GPU seed, tick or world order mismatch")
        target_gpu = np.array([float(gpu[f"target_{i}"]) for i in range(6)])
        current_gpu = np.array([float(gpu[f"current_{axis}_mps"]) for axis in "xyz"])
        if not np.allclose(target_gpu, cpu["target"], atol=1.e-7, rtol=0.) or not np.allclose(
                current_gpu, cpu["current"], atol=1.e-7, rtol=0.):
            raise ValueError("GPU and CPU input or water current do not match")
        if not np.isclose(float(gpu["voltage_v"]), cpu["voltage"], atol=1.e-5, rtol=0.):
            raise ValueError("GPU and CPU ESC voltage does not match")
        position = np.array([float(gpu[f"{axis}_m"]) for axis in "xyz"])
        velocity = np.array([float(gpu[f"v{axis}_mps"]) for axis in "xyz"])
        rpm = np.array([float(gpu[f"rpm_{i}"]) for i in range(6)])
        force = np.array([float(gpu[f"force_{i}_n"]) for i in range(6)])
        if not all(np.isfinite(a).all() for a in (position, velocity, rpm, force)):
            raise ValueError("GPU endpoint is nonfinite")
        error = dict(world=world, position_error_m=float(np.linalg.norm(position - cpu["position"])),
                     velocity_error_mps=float(np.linalg.norm(velocity - cpu["velocity"])),
                     rpm_max_absolute_error=float(np.max(np.abs(rpm - cpu["rpm"]))),
                     force_max_absolute_error_n=float(np.max(np.abs(force - cpu["force"]))),
                     rpm_within_tolerance=bool(np.all(np.abs(rpm - cpu["rpm"]) <= .05 + 1.e-4*np.abs(cpu["rpm"]))),
                     force_within_tolerance=bool(np.all(np.abs(force - cpu["force"]) <= .002 + 1.e-4*np.abs(cpu["force"]))),
                     cpu_contact_count=cpu["contact_count"])
        # Older archives lack attitude and angular rate. Never silently accept a truncated group.
        quat_fields = [f"q{axis}" for axis in ("x", "y", "z", "w")]
        angular_fields = [f"w{axis}_rad_s" for axis in "xyz"]
        for fields in (quat_fields, angular_fields):
            if any(k in gpu for k in fields) and not all(k in gpu for k in fields):
                raise ValueError("Incomplete GPU endpoint fields")
        if all(field in gpu for field in quat_fields):
            other = np.array([float(gpu[field]) for field in quat_fields])
            if not np.isfinite(other).all() or abs(np.linalg.norm(other) - 1.) > 1.e-4:
                raise ValueError("Invalid GPU quaternion")
            other /= np.linalg.norm(other)
            ref = cpu["quaternion"] / np.linalg.norm(cpu["quaternion"])
            if np.dot(other, ref) < 0.:
                other = -other
            # Unit quaternion chord with the nearest sign avoids acos near one.
            error["attitude_geodesic_error_rad"] = float(
                4*np.arctan2(np.linalg.norm(other - ref), np.linalg.norm(other + ref)))
        else:
            error["attitude_geodesic_error_rad"] = None
        if all(field in gpu for field in angular_fields):
            other = np.array([float(gpu[field]) for field in angular_fields])
            if not np.isfinite(other).all():
                raise ValueError("Invalid GPU angular velocity")
            error["angular_velocity_error_rad_s"] = float(np.linalg.norm(other - cpu["angular_velocity"]))
        else:
            error["angular_velocity_error_rad_s"] = None
        results.append(error)
    return results


def run(output, worlds, steps, seed, current_spread, gpu_dir=None, profile=PROFILES[0]):
    if worlds < 1 or steps < 1 or not np.isfinite(current_spread) or current_spread < 0.:
        raise ValueError("Expected positive worlds/steps and nonnegative finite current spread")
    output.mkdir(parents=True, exist_ok=False)
    started = time.perf_counter()
    seeds, commands = seeded_inputs(worlds, steps, seed)
    currents = world_currents(worlds, seed, current_spread)
    command_setup_s = time.perf_counter() - started
    identity = input_identity(profile, commands) if profile == "bluerov2_cad" else {}
    rows, simulation_wall_s = [], 0.
    with (output / "setup.log").open("w") as log:
        for world in range(worlds):
            result, duration = cpu_world(commands[:, world, :], currents[world], steps, log, profile)
            result["seed"] = int(seeds[world])
            rows.append(result)
            simulation_wall_s += duration
    with (output / "worlds.csv").open("w", newline="") as file:
        fields = ["world", "seed", "ticks", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw", "vx_mps", "vy_mps", "vz_mps",
                  "wx_rad_s", "wy_rad_s", "wz_rad_s", "current_x_mps", "current_y_mps", "current_z_mps", "voltage_v"]
        fields += [f"rpm_{i}" for i in range(6)] + [f"force_{i}_n" for i in range(6)] + [f"target_{i}" for i in range(6)]
        writer = csv.writer(file)
        writer.writerow(fields)
        for world, row in enumerate(rows):
            writer.writerow([world, row["seed"], row["ticks"], *row["position"], *row["quaternion"],
                             *row["velocity"], *row["angular_velocity"], *row["current"], row["voltage"],
                             *row["rpm"], *row["force"], *row["target"]])
    git = lambda *args: subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()
    software_versions = {x: version(x) for x in ("mujoco", "newton", "warp-lang")}
    comparison = None
    if gpu_dir is not None:
        match = dict(commit=git("rev-parse", "HEAD"), versions=software_versions, worlds=worlds, steps=steps, seed=seed, current_spread_mps=current_spread,
                     profile=profile, physics_dt_s=.0005, motor_update_ticks=20, motor_dt_s=.01)
        comparison = compare_worlds(rows, gpu_dir, {**match, **identity})
        with (output / "comparison.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(comparison[0]))
            writer.writeheader()
            writer.writerows(comparison)
    report = dict(created_utc=datetime.now(timezone.utc).isoformat(), commit=git("rev-parse", "HEAD"),
                  working_tree=git("status", "--short"), versions=software_versions,
                  engine="native MuJoCo CPU", profile=profile, worlds=worlds, steps=steps, seed=seed,
                  physics_dt_s=.0005, motor_dt_s=.01, motor_update_ticks=20, warmup_physics_steps=2,
                  current_spread_mps=current_spread, command_setup_s=command_setup_s,
                  summed_world_simulation_wall_s=simulation_wall_s,
                  aggregate_vehicle_steps_s=worlds*steps/simulation_wall_s,
                  gpu_comparison=str(gpu_dir.resolve()) if gpu_dir else None, endpoint_comparison=comparison,
                  limits=["Serial independent CPU worlds; no SITL, sensors, rendering or policy.",
                          "CPU command schedule is precomputed on Warp CPU outside the physics timer; GPU schedules on device inside its timer.",
                          "Simulation setup and two warmup steps are excluded from physics timing.",
                          "Endpoint errors do not replace trajectory RMSE or establish physical accuracy.",
                          "Only free-water, no-reset matches are supported. GPU contact count is not exported."])
    if identity:
        inclusive = sum(row["wall_with_endpoint_s"] for row in rows)
        report.update(**identity, contact_points=[row["contact_points"] for row in rows],
                      wall_with_endpoints_s=inclusive, vehicle_steps_with_endpoints_s=worlds*steps/inclusive,
                      limits=["Serial native physics without SITL, sensors or rendering.",
                              "Both inputs precomputed. Inclusive timings end after endpoint extraction.",
                              "Contact totals count points over all ticks. Endpoints are not trajectory errors."])
    (output / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=PROFILES, default=PROFILES[0])
    parser.add_argument("--worlds", type=int, default=32)
    parser.add_argument("--steps", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=731)
    parser.add_argument("--current-spread", type=float, default=0.)
    parser.add_argument("--gpu-dir", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run(args.output, args.worlds, args.steps, args.seed, args.current_spread, args.gpu_dir, args.profile)
    print(json.dumps({"worlds": result["worlds"], "aggregate_vehicle_steps_s": result["aggregate_vehicle_steps_s"]}))


if __name__ == "__main__":
    main()
