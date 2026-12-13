# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = [
#   "mujoco==4.1.0", "mujoco-warp==4.1.0", "newton[sim]==1.9.0",
#   "warp-lang==1.20.1", "numpy==1.26.4", "scipy==1.15.3", "trimesh==5.2.5",
# ]
# ///
"""Check a submerged BlueROV2 force path in isolation, without SITL or network I/O.

Run with uv run --no-project tools/check_newton_hydro.py --device cpu (or cuda:0).
This probe checks numerical agreement with a separate MuJoCo reference. It does
not estimate coefficients, validate hardware, or exercise the sensor bridge.
"""

import argparse
import json
from pathlib import Path

import mujoco as mj
import newton
from newton.solvers import SolverMuJoCo
import numpy as np
import warp as wp


ROOT = Path(__file__).resolve().parents[1] / "uuv_mujoco"


@wp.kernel
def submerged_load(
    poses: wp.array(dtype=wp.transform),
    twists: wp.array(dtype=wp.spatial_vector),
    forces: wp.array(dtype=wp.spatial_vector),
    coeff: wp.array(dtype=float),
    current: wp.vec3,
    hull: int,
    lift: float,
    lever: wp.vec3,
):
    # Newton stores the COM twist in world axes, linear components first.
    rot = wp.transform_get_rotation(poses[hull])
    v = wp.quat_rotate_inv(rot, wp.spatial_top(twists[hull]) - current)
    w = wp.quat_rotate_inv(rot, wp.spatial_bottom(twists[hull]))
    drag = wp.vec3()
    moment = wp.vec3()
    for i in range(3):
        drag[i] = -(coeff[i] + coeff[6 + i] * wp.abs(v[i])) * v[i]
        moment[i] = -(coeff[3 + i] + coeff[9 + i] * wp.abs(w[i])) * w[i]
    buoyancy = wp.vec3(0.0, 0.0, lift)
    f = wp.quat_rotate(rot, drag) + buoyancy
    t = wp.quat_rotate(rot, moment) + wp.cross(wp.quat_rotate(rot, lever), buoyancy)
    forces[hull] = forces[hull] + wp.spatial_vector(f, t)


def com_twist(model, data, hull):
    """Convert free-joint velocity at the body origin to the world COM twist."""
    mj.mj_kinematics(model, data)
    rotation = data.xmat[hull].reshape(3, 3)
    angular = rotation @ data.qvel[3:6]
    linear = data.qvel[:3] + np.cross(angular, rotation @ model.body_ipos[hull])
    return rotation, np.r_[linear, angular]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", choices=("cpu", "cuda:0"), default="cpu")
    args = parser.parse_args()
    scene = str(ROOT / "scenes/bluerov2_research_pool_scene.xml")
    profile = json.loads((ROOT / "config/sim_profiles_bluerov2.json").read_text())
    cfg = {**profile["bluerov2_standard"], **profile["bluerov2_cfd"]}
    if any(cfg["added_mass_linear"] + cfg["added_mass_angular"]):
        raise ValueError("The probe assumes zero added mass")
    a = np.array(cfg["linear_damping_linear"] + cfg["linear_damping_angular"])
    b = np.array(cfg["quadratic_damping_linear"] + cfg["quadratic_damping_angular"])

    ref = mj.MjModel.from_xml_path(scene)
    ref.opt.density = ref.opt.viscosity = 0.0
    dt = ref.opt.timestep
    h = ref.body("base_link").id
    lift = -ref.body_subtreemass[h] * ref.opt.gravity[2] * cfg["buoyancy_scale"]
    lever = ref.site("cob_site").pos - ref.body_ipos[h]

    builder = newton.ModelBuilder()
    SolverMuJoCo.register_custom_attributes(builder)
    builder.add_mjcf(scene, ctrl_direct=True)
    hull, = [i for i, name in enumerate(builder.body_label) if name.endswith("/base_link")]
    model = builder.finalize(device=args.device)
    solver = SolverMuJoCo(
        model, use_mujoco_cpu=args.device == "cpu", use_mujoco_contacts=True,
        integrator="implicit", density=0.0, viscosity=0.0, update_data_interval=1,
    )
    converted = solver.mj_model
    print(f"Sites {ref.nsite} -> {converted.nsite}, actuators {ref.nu} -> {converted.nu}, "
          f"MJCF sensors {ref.nsensor} -> {converted.nsensor}")
    if converted.nu != ref.nu or ref.nu != 6 or converted.nsite != ref.nsite:
        raise ValueError("Unexpected BlueROV2 layout")
    if converted.opt.density != 0 or converted.opt.viscosity != 0:
        raise ValueError("Native fluid forces must be disabled for this test")
    coeff = wp.array(np.r_[a, b], dtype=float, device=args.device)

    def compare(flow, command, steps):
        state, output = model.state(), model.state()
        newton.eval_fk(model, state.joint_q, state.joint_qd, state)
        control = model.control()
        control.mujoco.ctrl.assign(command.reshape(control.mujoco.ctrl.shape))
        current = wp.vec3(*flow)
        for _ in range(steps):
            state.clear_forces()
            wp.launch(
                submerged_load, dim=1, device=args.device,
                inputs=[state.body_q, state.body_qd, state.body_f, coeff,
                        current, hull, float(lift), wp.vec3(*lever)],
            )
            solver.step(state, output, control, None, dt)
            state, output = output, state

        # Independent CPU calculation. No force or state is fed back into Newton.
        data = mj.MjData(ref)
        data.ctrl[:] = command
        buoyancy = np.array([0.0, 0.0, lift])
        for _ in range(steps):
            rot, twist = com_twist(ref, data, h)
            relative = np.r_[rot.T @ (twist[:3] - flow), rot.T @ twist[3:]]
            resistance = -(a + b * np.abs(relative)) * relative
            data.xfrc_applied[h, :3] = rot @ resistance[:3] + buoyancy
            data.xfrc_applied[h, 3:] = rot @ resistance[3:] + np.cross(rot @ lever, buoyancy)
            mj.mj_step(ref, data)
            if data.ncon:
                raise RuntimeError("Free-water reference encountered contact")
        _, expected = com_twist(ref, data, h)
        error = np.abs(state.body_qd.numpy()[hull] - expected)
        position_error = np.linalg.norm(state.body_q.numpy()[hull, :3] - data.qpos[:3])
        return np.array([max(error[:3]), max(error[3:]), position_error])

    zero = np.zeros(6, dtype=np.float32)
    cases = [(np.zeros(3), zero)]
    cases += [(sign * 0.5 * axis, zero) for axis in np.eye(3) for sign in (-1, 1)]
    cases += [(np.zeros(3), cmd) for cmd in np.eye(6, dtype=np.float32)]
    errors = np.array([compare(flow, cmd, 1) for flow, cmd in cases])
    peak = errors.max(axis=0)
    print("Maximum one-step differences (m/s, rad/s, m)", peak)
    np.testing.assert_array_less(peak, [1e-7, 1e-7, 1e-6])

    # Exercise translation, angular damping and the restoring moment together.
    pulse = np.array([-1, -1, 1, 1, 0.5, -0.3], dtype=np.float32)
    end = compare(np.array([0.2, -0.1, 0.05]), pulse, round(1.0 / dt))
    print("One-second endpoint differences (m/s, rad/s, m)", end)
    np.testing.assert_array_less(end, [1e-4, 1e-4, 1e-3])
    print(f"{args.device} passed {len(cases)} isolated steps and one combined trajectory")


if __name__ == "__main__":
    main()
