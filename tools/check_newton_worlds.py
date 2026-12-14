"""Advance independent, submerged BlueROV2 worlds with Newton and Warp.

Uses the engine comparator's frozen scene and timing windows. Even worlds get
its direct commands, odd worlds their negation. Only the initial setup and
endpoints require host arrays. There is no station, pacing or T200 model.
"""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import mujoco as mj
import newton
from newton.solvers import SolverMuJoCo
import numpy as np
import warp as wp

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "uuv_mujoco")]
from physics.newton_hull_batch import NewtonHullBatch
from sim.physics.displacement_geometry import displacement_geometry
from sim.physics.distributed_hydrodynamics import DistributedHullHydrodynamics
from tools.compare_engines import scene_bundle, validate_config


def submerged_config(config):
    """Use the eight sealed centroids, normalized volume and scene trim.

    This probe is limited to full immersion. The inclusion bounds on each
    patch are conservative enclosing radii, not a surface clipping model.
    """
    validate_config(config)
    profile = Path(config["profile_path"]).read_bytes()
    if (scene_bundle(config["scene_path"]) != config["source_bundle"]
            or hashlib.sha256(profile).hexdigest() != config["profile_sha256"]
            or config["profile_name"] != "bluerov2_cfd"):
        raise ValueError("expected the unchanged BlueROV2 comparison inputs")
    profiles = json.loads(profile)
    cfg = {**profiles["bluerov2_standard"], **profiles[config["profile_name"]]}
    if any(cfg["added_mass_linear"] + cfg["added_mass_angular"]):
        raise ValueError("only the diagonal damping probe is supported")
    scene = mj.MjModel.from_xml_path(config["scene_path"])
    names = profiles["bluerov2_displacement"]["displacement_geoms"]
    solids = displacement_geometry(scene, mj, names)
    shift = scene.site("cob_site").pos - solids.center
    neutral = scene.body_subtreemass[scene.body("base_link").id] / scene.opt.density
    patches = [dict(name=name, position_body_m=(p.center + shift).tolist(),
                    normal_body=[0., 0., 1.], area_m2=0., half_height_m=float(np.linalg.norm(p.size)),
                    volume_share_m3=neutral * p.volume / solids.volume)
               for name, p in zip(names, solids.solids, strict=True)]
    payload = dict(active=True, calibration_status="submerged_probe",
                   coefficient_provenance="Selected comparison profile and MJCF sealed centers",
                   fluid_density_kg_m3=float(scene.opt.density), gravity_mps2=-float(scene.opt.gravity[2]),
                   residual_linear_damping=cfg["linear_damping_linear"] + cfg["linear_damping_angular"],
                   residual_quadratic_damping=cfg["quadratic_damping_linear"] + cfg["quadratic_damping_angular"],
                   patches=patches)
    return DistributedHullHydrodynamics.from_profile(
        dict(distributed_hydrodynamics=payload, buoyancy_scale=cfg["buoyancy_scale"])).config


def run(config, count, graph=False):
    cfg = submerged_config(config)
    dt = config["timestep_s"]
    warmup, steps = [round(config[key]/dt) for key in ("warmup_s", "duration_s")]
    if count < 1 or (graph and steps % 2):
        raise ValueError("need positive world count and even measured steps for graph replay")
    device = "cuda:0"
    template = newton.ModelBuilder()
    SolverMuJoCo.register_custom_attributes(template)
    template.add_mjcf(config["scene_path"], ctrl_direct=True)
    builder = newton.ModelBuilder()
    SolverMuJoCo.register_custom_attributes(builder)
    builder.replicate(template, copy_count=count, separate_worlds=True)
    ids = [i for i, label in enumerate(builder.body_label) if label.endswith("/base_link")]
    model = builder.finalize(device=device)
    solver = SolverMuJoCo(model, use_mujoco_cpu=False, use_mujoco_contacts=True,
                          integrator="implicit", density=0., viscosity=0., update_data_interval=1)
    hydro = NewtonHullBatch(cfg, model, ids)
    flow = np.asarray(config["current_world_mps"])
    hydro.batch.assign(reference_current=np.tile(flow, (count, 1)),
                       currents=np.tile(flow, (count, cfg.patch_count, 1)))
    state, output = model.state(), model.state()
    newton.eval_fk(model, state.joint_q, state.joint_qd, state)
    control = model.control()
    command = np.tile(np.asarray(config["command"], dtype=np.float32), (count, 1))
    command[1::2] *= -1
    control.mujoco.ctrl.assign(command.reshape(control.mujoco.ctrl.shape))

    def step():
        nonlocal state, output
        state.clear_forces()
        hydro.apply(state)
        solver.step(state, output, control, None, dt)
        state, output = output, state

    for _ in range(warmup):
        step()
    wp.synchronize_device(device)
    if graph:
        # Two steps return to the original pair of state buffers. Capture
        # records operations without advancing the simulation.
        with wp.ScopedCapture(device=device) as capture:
            step()
            step()
        wp.synchronize_device(device)
    start = time.perf_counter_ns()
    if graph:
        for _ in range(steps // 2):
            wp.capture_launch(capture.graph)
    else:
        for _ in range(steps):
            step()
    wp.synchronize_device(device)
    elapsed = (time.perf_counter_ns() - start) / 1e9
    endpoints = np.column_stack((state.body_q.numpy()[ids], state.body_qd.numpy()[ids]))
    if not np.isfinite(endpoints).all() or not np.all(hydro.batch.fractions.numpy() == 1.):
        raise ValueError("invalid endpoint or incomplete immersion on final force evaluation")
    for group in (endpoints[::2], endpoints[1::2]):
        if len(group):
            np.testing.assert_allclose(group, np.broadcast_to(group[0], group.shape), atol=2.e-5, rtol=0)
    if count > 1 and np.linalg.norm(endpoints[0, 7:10] - endpoints[1, 7:10]) < 1.e-5:
        raise ValueError("opposite commands did not produce distinct velocities")
    return dict(worlds=count, patches=cfg.patch_count, graph=graph, warmup_steps=warmup,
                measured_steps=steps, dt_s=dt, wall_s=elapsed, world_steps_s=count*steps/elapsed,
                batch_steps_s=steps/elapsed, endpoints_xyz_xyzw_com_twist=endpoints.tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("common", type=Path, help="common.json produced by compare_engines.py prepare")
    parser.add_argument("output", type=Path)
    parser.add_argument("--sizes", type=int, nargs="+", default=[1, 8, 32])
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--graph", action="store_true")
    args = parser.parse_args()
    if args.repeats < 1 or not args.sizes or args.sizes[0] != 1 or min(args.sizes) < 1:
        parser.error("run one world first and use positive sizes and repeats")
    raw = args.common.read_bytes()
    config = json.loads(raw)
    args.output.mkdir(parents=True, exist_ok=False)
    reference = None
    for repeat in range(1, args.repeats + 1):
        order = args.sizes if repeat % 2 else args.sizes[::-1]
        for count in order:
            result = run(config, count, args.graph)
            first = result["endpoints_xyz_xyzw_com_twist"][0]
            if reference is None:
                reference = first
            np.testing.assert_allclose(first, reference, rtol=0, atol=2.e-5)
            result.update(repeat=repeat, common_sha256=hashlib.sha256(raw).hexdigest())
            path = args.output / f"worlds-{count}-{repeat}.json"
            with path.open("x") as stream:
                json.dump(result, stream, indent=2, allow_nan=False)
                stream.write("\n")
            print(path, round(result["world_steps_s"], 2), "world steps/s", flush=True)


if __name__ == "__main__":
    main()
