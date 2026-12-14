"""Export a fixed world wrench about the COM from the one-vehicle reference.

Run from the simulator repository. This probe compares free rigid integration.
It never infers physical prediction error from agreement with the reference.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path.cwd()))
from tools.compare_engines import validate_config, scene_bundle


def export(common, out):
    c = json.loads(common.read_bytes())
    validate_config(c)
    raw = Path(c["profile_path"]).read_bytes()
    if scene_bundle(c["scene_path"]) != c["source_bundle"] or hashlib.sha256(raw).hexdigest() != c["profile_sha256"]:
        raise ValueError("Changed model inputs")
    profiles = json.loads(raw)
    cfg = {**profiles["bluerov2_standard"], **profiles[c["profile_name"]]}
    model = mj.MjModel.from_xml_path(c["scene_path"])
    dt = c["timestep_s"]
    model.opt.timestep = dt
    model.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICIT
    model.opt.density = model.opt.viscosity = 0.
    model.opt.disableflags |= mj.mjtDisableBit.mjDSBL_SENSOR
    if model.nv != 12 or model.nu != 6 or any(cfg["added_mass_linear"]+cfg["added_mass_angular"]):
        raise ValueError("Require a single free Standard6 without added mass")
    h = model.body("base_link").id
    com = model.body_ipos[h]
    mass = model.body_subtreemass[h]
    inertia = model.body_inertia[h]
    np.testing.assert_allclose(model.body_iquat[h], [1, 0, 0, 0])
    np.testing.assert_allclose(model.qpos0[3:7], [1, 0, 0, 0])
    center0 = model.qpos0[:3] + com
    lift = -mass * model.opt.gravity * cfg["buoyancy_scale"]
    lever = model.site("cob_site").pos - com
    a = np.array(cfg["linear_damping_linear"] + cfg["linear_damping_angular"])
    b = np.array(cfg["quadratic_damping_linear"] + cfg["quadratic_damping_angular"])
    data = mj.MjData(model)
    data.ctrl[:] = c["command"]
    sites = model.actuator_trnid[:, 0]
    assert np.all(model.actuator_trntype == mj.mjtTrn.mjTRN_SITE)
    np.testing.assert_allclose(model.site_quat[sites], np.tile([1., 0., 0., 0.], (6, 1)))
    site_force = model.actuator_gear[:, :3]*data.ctrl[:, None]
    motor_force = site_force.sum(axis=0)
    motor_torque = np.cross(model.site_pos[sites]-com, site_force).sum(axis=0)
    np.testing.assert_allclose(model.actuator_gear[:, 3:], 0.)
    n = round((c["duration_s"]+c["warmup_s"])/dt)
    loads, states = [], []

    def state():
        mj.mj_kinematics(model, data)
        r = data.xmat[h].reshape(3, 3)
        w = r @ data.qvel[3:6]
        v = data.qvel[:3] + np.cross(w, r @ com)
        return r, v, w

    for i in range(n):
        rotation, v, w = state()
        nu = np.r_[rotation.T @ (v-c["current_world_mps"]), rotation.T @ w]
        drag = -(a + b*np.abs(nu))*nu
        data.xfrc_applied[h, :3] = rotation @ drag[:3]+lift
        data.xfrc_applied[h, 3:] = rotation @ drag[3:]+np.cross(rotation @ lever, lift)
        loads.append(np.r_[data.xfrc_applied[h, :3]+mass*model.opt.gravity+rotation @ motor_force,
                           data.xfrc_applied[h, 3:]+rotation @ motor_torque])
        mj.mj_step(model, data)
        if data.ncon:
            raise RuntimeError("Contact invalidates open water")
        r, v, w = state()
        states.append(np.r_[(i+1)*dt, data.qpos[:3]+r @ com-center0, data.qpos[4:7], data.qpos[3], v, w])
    # The source has six 10 mg visual rotor hinges. Use the same reduced
    # single rigid body and zero gravity for every integration comparison.
    diagonal = " ".join(map(str, inertia))
    proxy = mj.MjModel.from_xml_string(f"""<mujoco><option gravity="0 0 0" timestep="{dt}"
        integrator="implicit"/><worldbody><body><freejoint/>
        <inertial pos="0 0 0" mass="{mass}" diaginertia="{diagonal}"/>
        </body></worldbody></mujoco>""")
    body = mj.MjData(proxy)
    baseline = []
    for load in loads:
        body.xfrc_applied[1] = load
        mj.mj_step(proxy, body)
        mj.mj_kinematics(proxy, body)
        w = body.xmat[1].reshape(3, 3) @ body.qvel[3:6]
        baseline.append(np.r_[body.time, body.qpos[:3], body.qpos[4:7], body.qpos[3], body.qvel[:3], w])
    np.testing.assert_allclose(np.cumsum(np.array(loads)[:, :3], axis=0)*dt/mass,
                               np.array(baseline)[:, 8:11], atol=1e-11, rtol=1e-11)
    out.mkdir(parents=True, exist_ok=False)
    header = " ".join(map(str, (n, dt, mass, *inertia)))
    np.savetxt(out/"loads.txt", loads, header=header, comments="")
    np.savetxt(out/"source.txt", states)
    np.savetxt(out/"native.txt", baseline)
    manifest = dict(steps=n, dt_s=dt, mass_kg=float(mass), diagonal_kg_m2=inertia.tolist(),
        common_sha256=hashlib.sha256(common.read_bytes()).hexdigest(),
        loads_sha256=hashlib.sha256((out/"loads.txt").read_bytes()).hexdigest(),
        native_sha256=hashlib.sha256((out/"native.txt").read_bytes()).hexdigest(),
        origin= center0.tolist(), native_final_body_position=data.qpos[:3].tolist(),
        fields="time_s, COM displacement xyz m, xyzw, v_COM xyz m/s, omega xyz rad/s",
        scope="Fixed net world force and COM torque including gravity. Disable every native external load.")
    (out/"manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False)+"\n")
    print(manifest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("common", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    export(args.common, args.out)
