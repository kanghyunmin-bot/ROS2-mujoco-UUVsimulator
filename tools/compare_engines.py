"""Matched, bounded submerged engine-only native/Newton CPU/MJWarp adapter.

The common 6-DOF load is the existing isolated probe equation. Every measured
step includes force evaluation, solver work and a host copy of world pose and
COM twist. It excludes sensors, T200 conversion, SITL, rendering and pacing.
The original research scene is never edited. Short free-water windows only;
this adapter is not a long-run or real-time qualification.
"""

import argparse
import hashlib
from importlib.metadata import version
import json
import math
from pathlib import Path
import os
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.compare_platforms import digest, validate_manifest


def validate_config(config):
    for name in ("timestep_s", "duration_s", "warmup_s"):
        value = config[name]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be positive and finite")
        if not math.isclose(value / config["timestep_s"], round(value / config["timestep_s"]), abs_tol=1e-9):
            raise ValueError("windows must contain an integer number of timesteps")
    if config["warmup_s"] + config["duration_s"] > 1.0:
        raise ValueError("this free-water adapter is bounded to one simulated second including warmup")
    for name, size in (("current_world_mps", 3), ("command", 6)):
        values = config[name]
        if not isinstance(values, list) or len(values) != size or any(isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x) for x in values):
            raise ValueError(f"invalid {name}")
    if config.get("readback") != "world_pose_com_twist_each_step":
        raise ValueError("each step must include world pose and COM twist host readback")
    for name in ("scene_path", "profile_path"):
        if not Path(config[name]).is_absolute() or not Path(config[name]).is_file():
            raise ValueError(f"{name} must be an existing absolute file")


def scene_bundle(scene):
    """Freeze XML includes and file assets used by the common scene."""
    files, pending = {}, [Path(scene).resolve()]
    main_dir = Path(scene).resolve().parent
    while pending:
        path = pending.pop()
        if str(path) in files:
            continue
        files[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
        if path.suffix.lower() != ".xml":
            continue
        tree = ET.parse(path)
        compiler = tree.find("compiler")
        mesh_dir = compiler.get("meshdir", "") if compiler is not None else ""
        texture_dir = compiler.get("texturedir", "") if compiler is not None else ""
        for element in tree.iter():
            filename = element.get("file")
            if not filename:
                continue
            subdir = mesh_dir if element.tag == "mesh" else texture_dir if element.tag == "texture" else ""
            candidates = [path.parent / subdir / filename, main_dir / subdir / filename, path.parent / filename, main_dir / filename]
            match = next((candidate.resolve() for candidate in candidates if candidate.is_file()), None)
            if match is None:
                raise ValueError(f"unresolved scene asset: {filename}")
            pending.append(match)
    return files


def prepare(directory, duration=.1, warmup=.02, repeats=3):
    """Create a frozen common configuration and three paired native run entries."""
    if repeats < 1:
        raise ValueError("repeats must be positive")
    config = dict(scene_path=str(ROOT / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"), profile_path=str(ROOT / "uuv_mujoco/config/sim_profiles_bluerov2.json"), profile_name="bluerov2_cfd", timestep_s=.0005, duration_s=duration, warmup_s=warmup, current_world_mps=[.2, -.1, .05], command=[-1., -1., 1., 1., .5, -.3], readback="world_pose_com_twist_each_step")
    validate_config(config)
    bundle = scene_bundle(config["scene_path"])
    profile_hash = hashlib.sha256(Path(config["profile_path"]).read_bytes()).hexdigest()
    conditions = dict(vehicle="BlueROV2 Standard six direct-force actuators; submerged isolated probe", geometry_sha256=digest(bundle), physical_parameters_sha256=profile_hash, input_sha256=digest({"current_world_mps": config["current_world_mps"], "direct_actuator_command": config["command"]}), initial_state={"pose": "common scene default free joint", "velocity": "zero", "frame": "ENU world, FLU body; host quaternion xyzw", "warmup_trajectory": "continuous from scene default, identical current and direct command"}, timestep_s=config["timestep_s"], duration_s=duration, warmup_s=warmup, sensors={}, rendering="disabled", control_path="constant direct actuator forces; host world pose and COM twist copied every step; unpaced")
    directory.mkdir(parents=True, exist_ok=False)
    config["source_bundle"] = bundle
    config["profile_sha256"] = profile_hash
    config["conditions"] = conditions
    path = (directory / "common.json").resolve()
    path.write_text(json.dumps(config, indent=2) + "\n")
    config_hash = hashlib.sha256(path.read_bytes()).hexdigest()
    versions = {name: version(name) for name in ("mujoco", "newton", "mujoco-warp", "warp-lang", "numpy")}
    runs = []
    # Rotate platform order to reduce a fixed ordering bias over repeats.
    engines = ["native", "newton-cpu", "mjwarp"]
    for repeat in range(1, repeats + 1):
        order = engines[(repeat - 1) % 3:] + engines[:(repeat - 1) % 3]
        for engine in order:
            runs.append(dict(id=f"{engine}-{repeat}", platform=engine, version=versions, repeat=repeat, command=[sys.executable, str(Path(__file__).resolve()), "run", "--config", str(path), "--engine", engine], cwd=str(ROOT), configuration_path=str(path), configuration_sha256=config_hash, process_scope="native_tree", ready_marker="ENGINE_COMPARATOR_READY", timeout_s=180, conditions=conditions))
    manifest = dict(schema_version=1, purpose="comparison", conditions=conditions, runs=runs)
    validate_manifest(manifest)
    (directory / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return directory / "manifest.json"


def run(config, engine):
    validate_config(config)
    if scene_bundle(config["scene_path"]) != config["source_bundle"] or hashlib.sha256(Path(config["profile_path"]).read_bytes()).hexdigest() != config["profile_sha256"]:
        raise ValueError("scene assets or profile changed since preparation")
    identity = digest(config["conditions"])
    if os.environ.get("UUV_COMPARISON_CONDITION_SHA256") != identity:
        raise ValueError("run through compare_platforms.py with the paired manifest")
    import mujoco as mj
    import numpy as np
    # Same COM conversion as the isolated probe, without importing Newton on
    # the native startup path. MuJoCo free-joint angular velocity is body-local.
    def com_twist(model, data, hull):
        mj.mj_kinematics(model, data)
        rotation = data.xmat[hull].reshape(3, 3)
        angular = rotation @ data.qvel[3:6]
        linear = data.qvel[:3] + np.cross(angular, rotation @ model.body_ipos[hull])
        return rotation, np.r_[linear, angular]

    profiles = json.loads(Path(config["profile_path"]).read_text())
    cfg = {**profiles["bluerov2_standard"], **profiles[config["profile_name"]]}
    if any(cfg["added_mass_linear"] + cfg["added_mass_angular"]):
        raise ValueError("isolated probe requires zero added mass")
    a = np.array(cfg["linear_damping_linear"] + cfg["linear_damping_angular"])
    b = np.array(cfg["quadratic_damping_linear"] + cfg["quadratic_damping_angular"])
    ref = mj.MjModel.from_xml_path(config["scene_path"])
    ref.opt.timestep = config["timestep_s"]
    ref.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICIT
    ref.opt.density = ref.opt.viscosity = 0.
    ref.opt.disableflags |= mj.mjtDisableBit.mjDSBL_SENSOR
    h = ref.body("base_link").id
    lift = -ref.body_subtreemass[h] * ref.opt.gravity[2] * cfg["buoyancy_scale"]
    lever = ref.site("cob_site").pos - ref.body_ipos[h]
    flow = np.array(config["current_world_mps"])
    command = np.array(config["command"], dtype=np.float32)
    dt = config["timestep_s"]
    if engine == "native":
        data = mj.MjData(ref)
        data.ctrl[:] = command
        buoyancy = np.array([0., 0., lift])
        def step():
            rotation, twist = com_twist(ref, data, h)
            relative = np.r_[rotation.T @ (twist[:3] - flow), rotation.T @ twist[3:]]
            resistance = -(a + b * np.abs(relative)) * relative
            data.xfrc_applied[h, :3] = rotation @ resistance[:3] + buoyancy
            data.xfrc_applied[h, 3:] = rotation @ resistance[3:] + np.cross(rotation @ lever, buoyancy)
            mj.mj_step(ref, data)
            if data.ncon:
                raise RuntimeError("bounded free-water adapter encountered contact")
            _, twist = com_twist(ref, data, h)
            return np.r_[data.qpos[:3], data.qpos[4:7], data.qpos[3]].copy(), twist.copy()
    else:
        import newton
        from newton.solvers import SolverMuJoCo
        import warp as wp
        from uuv_mujoco.physics.warp_submerged import submerged_load
        device = "cpu" if engine == "newton-cpu" else "cuda:0"
        builder = newton.ModelBuilder()
        SolverMuJoCo.register_custom_attributes(builder)
        builder.add_mjcf(config["scene_path"], ctrl_direct=True)
        hull, = [i for i, name in enumerate(builder.body_label) if name.endswith("/base_link")]
        model = builder.finalize(device=device)
        solver = SolverMuJoCo(model, use_mujoco_cpu=engine == "newton-cpu", use_mujoco_contacts=True, integrator="implicit", density=0., viscosity=0., update_data_interval=1)
        state, output = model.state(), model.state()
        newton.eval_fk(model, state.joint_q, state.joint_qd, state)
        control = model.control()
        control.mujoco.ctrl.assign(command.reshape(control.mujoco.ctrl.shape))
        coeff = wp.array(np.r_[a, b], dtype=float, device=device)
        current, arm = wp.vec3(*flow), wp.vec3(*lever)
        def step():
            nonlocal state, output
            state.clear_forces()
            wp.launch(submerged_load, dim=1, device=device, inputs=[state.body_q, state.body_qd, state.body_f, coeff, current, hull, float(lift), arm])
            solver.step(state, output, control, None, dt)
            state, output = output, state
            # Every step includes device synchronization and host transfer.
            return state.body_q.numpy()[hull].copy(), state.body_qd.numpy()[hull].copy()
    for _ in range(round(config["warmup_s"] / dt)):
        pose, twist = step()
    print("ENGINE_COMPARATOR_READY", flush=True)
    count = round(config["duration_s"] / dt)
    timings = []
    started = time.perf_counter_ns()
    for _ in range(count):
        at = time.perf_counter_ns()
        pose, twist = step()
        timings.append((time.perf_counter_ns() - at) / 1e6)
    wall = (time.perf_counter_ns() - started) / 1e9
    if not np.all(np.isfinite(pose)) or not np.all(np.isfinite(twist)):
        raise FloatingPointError("nonfinite endpoint")
    result = dict(condition_sha256=identity, warmup_s=config["warmup_s"], steps=count, simulated_seconds=count * dt, wall_seconds=wall, compute_ms=timings, evidence={"engine": engine, "profile": config["profile_name"], "state_copy": "world pose xyzw and COM twist linear then angular, every step", "position_world_m": pose[:3].tolist(), "quaternion_xyzw": pose[3:].tolist(), "com_twist_world": twist.tolist(), "scope": "bounded submerged rigid-body plus external buoyancy/diagonal damping; no T200/SITL/sensors/pacing"})
    print("PLATFORM_METRICS=" + json.dumps(result, allow_nan=False), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "run"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--engine", choices=("native", "newton-cpu", "mjwarp"))
    parser.add_argument("--duration", type=float, default=.1)
    parser.add_argument("--warmup", type=float, default=.02)
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    if args.action == "prepare":
        if args.output is None:
            parser.error("prepare requires --output")
        print(prepare(args.output, args.duration, args.warmup, args.repeats))
    else:
        if args.config is None or args.engine is None:
            parser.error("run requires --config and --engine")
        run(json.loads(args.config.read_text()), args.engine)


if __name__ == "__main__":
    main()
