"""CPU Newton SolverMuJoCo bridge for the BlueROV2 pool."""

from pathlib import Path

import numpy as np

from .rigid_math import _cross


def _rotation(mj, q):
    flat = np.empty(9)
    mj.mju_quat2Mat(flat, q)
    return flat.reshape(3, 3)


def _validate_import(mj, source, converted):
    """Reject incompatible inertias, actuator mappings and collision geometry."""
    def match(label, a, b):
        if a.shape != b.shape or not np.allclose(a, b, rtol=2e-5, atol=2e-6):
            raise ValueError(f"Newton import changed {label}")

    if (source.body("base_link").id != 1 or source.nv != 12 or source.nu != 6
            or converted.nv != source.nv or converted.nu != source.nu
            or converted.nbody != source.nbody or converted.nsite != source.nsite
            or converted.nsensor or source.jnt_type[0] != mj.mjtJoint.mjJNT_FREE
            or source.neq or source.ntendon or source.na):
        raise ValueError("Expected a standard six-thruster BlueROV2 pool")
    for key in ("body_mass", "body_ipos", "body_parentid", "body_pos", "jnt_type",
                "dof_armature", "dof_damping", "actuator_gear", "actuator_ctrlrange",
                "actuator_ctrllimited", "site_bodyid", "site_pos"):
        match(key, getattr(source, key), getattr(converted, key))
    for i in range(1, source.nbody):
        def inertia(model):
            r = _rotation(mj, model.body_iquat[i])
            return (r * model.body_inertia[i]) @ r.T
        match("body inertia", inertia(source), inertia(converted))
    for i in range(source.nsite):
        # Newton qualifies names and appends a numeric suffix.
        name = converted.site(i).name.rsplit("/", 1)[-1].rsplit("_", 1)[0]
        if name != source.site(i).name:
            raise ValueError(f"Newton site order changed at {i}")
        match(name, _rotation(mj, source.site_quat[i]), _rotation(mj, converted.site_quat[i]))
    match("actuator sites", source.actuator_trnid[:, 0], converted.actuator_trnid[:, 0])
    mask = (source.geom_contype != 0) | (source.geom_conaffinity != 0)
    for key in ("geom_contype", "geom_conaffinity", "geom_type", "geom_bodyid", "geom_pos"):
        match(key, getattr(source, key)[mask], getattr(converted, key))
    # A cylinder has two physical dimensions. Some importers repeat its radius
    # in the third slot, which MuJoCo ignores for this primitive.
    for i, kind in enumerate(converted.geom_type):
        # MuJoCo planes collide infinitely. Their sizes are rendering extents
        # and grid spacing. Type, body, mask, position and rotation still match.
        if kind == mj.mjtGeom.mjGEOM_PLANE:
            continue
        columns = 2 if kind == mj.mjtGeom.mjGEOM_CYLINDER else 3
        match("collision dimensions", source.geom_size[mask][i, :columns], converted.geom_size[i, :columns])
    for a, b in zip(source.geom_quat[mask], converted.geom_quat, strict=True):
        match("collision orientation", _rotation(mj, a), _rotation(mj, b))
    match("gravity", source.opt.gravity, converted.opt.gravity)


class NewtonMuJoCoStep:
    """Integrate in Newton once. The source scene provides geometry and mount metadata."""

    def __init__(self, mj, model, scene):
        if not mj.__version__.startswith("4.1."):
            raise RuntimeError("Run make setup to install MuJoCo 4.1 for newton-mujoco")
        import newton
        from newton.solvers import SolverMuJoCo

        if model.opt.density or model.opt.viscosity:
            raise ValueError("Select custom hydrodynamics with native drag disabled")
        self.mj, self.model = mj, model
        builder = newton.ModelBuilder()
        SolverMuJoCo.register_custom_attributes(builder)
        builder.add_mjcf(str(Path(scene).resolve()), ctrl_direct=True)
        if not builder.body_label[0].endswith("/base_link"):
            raise ValueError("The first Newton body must be the hull")
        rigid = builder.finalize(device="cpu")
        self.solver = SolverMuJoCo(
            rigid, use_mujoco_cpu=True, use_mujoco_contacts=True,
            integrator="implicit", density=0., viscosity=0.,
        )
        # The profile moves only this passive hydrostatic marker after XML
        # loading. Newton rereads the original XML, so mirror it before the
        # same strict comparison of all sites, inertias and actuators.
        cob = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE, "cob_site")
        converted = self.solver.mj_model
        if (0 <= cob < converted.nsite and model.site_bodyid[cob] == 1
                and cob not in model.actuator_trnid[:, 0]
                and converted.site(cob).name.rsplit("/", 1)[-1].rsplit("_", 1)[0] == "cob_site"):
            converted.site_pos[cob] = model.site_pos[cob]
        _validate_import(mj, model, converted)
        self.warning_data = self.solver.mj_data
        self.src, self.dst, self.ctrl = rigid.state(), rigid.state(), rigid.control()
        self.q = self.src.joint_q.numpy()
        self.qd = self.src.joint_qd.numpy()
        self.forces = self.src.body_f.numpy()
        self.control = self.ctrl.mujoco.ctrl.numpy().reshape(-1)
        self.com = model.body_ipos[1].copy()
        self.rot = np.empty(9)
        print("[physics] Newton SolverMuJoCo CPU, custom loads, zero imported sensors", flush=True)

    def __getattr__(self, name):
        return getattr(self.mj, name)

    def mj_step(self, model, data):
        """Push free-joint state and world COM loads, then mirror the single integrated step."""
        if model is not self.model or np.any(data.qfrc_applied):
            raise ValueError("Newton needs the original scene and Cartesian loads only")
        dt = float(model.opt.timestep)
        mj = self.mj
        mj.mju_quat2Mat(self.rot, data.qpos[3:7])
        r = self.rot.reshape(3, 3)
        self.q[:3] = data.qpos[:3]
        self.q[3:6] = data.qpos[4:7]
        self.q[6] = data.qpos[3]
        self.q[7:] = data.qpos[7:]
        # Newton free joints use a world-space COM twist in linear, angular order.
        omega = r @ data.qvel[3:6]
        self.qd[:3] = data.qvel[:3] + _cross(omega, r @ self.com)
        self.qd[3:6] = omega
        self.qd[6:] = data.qvel[6:]
        self.forces[:] = data.xfrc_applied[1:]
        self.control[:] = data.ctrl
        result = self.solver.mj_data
        result.time = data.time
        self.solver.step(self.src, self.dst, self.ctrl, None, dt)
        if abs(result.time - data.time - dt) > 1e-9:
            raise RuntimeError("Newton clock discontinuity")
        # Read CPU solver output before float32 conversion. Accumulate the local
        # increment so a small translation at a distant world origin is retained.
        data.qpos[:3] += result.qpos[:3] - self.q[:3]
        data.qpos[3:] = result.qpos[3:]
        data.qvel[:] = result.qvel
        data.qacc[:] = result.qacc
        data.time = result.time
        # Update transforms, contact count and velocities for the existing loads,
        # renderer and ray queries. No second acceleration solve or integration.
        mj.mj_fwdPosition(model, data)
        mj.mj_fwdVelocity(model, data)
