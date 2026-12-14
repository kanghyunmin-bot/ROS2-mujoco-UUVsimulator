"""CPU Newton SolverMuJoCo bridge for single-free-body vehicle scenes."""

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

    if (source.nbody < 2 or source.njnt < 1 or source.nu < 1
            or source.body_parentid[1] != 0
            or source.jnt_bodyid[0] != 1
            or source.jnt_qposadr[0] != 0 or source.jnt_dofadr[0] != 0
            or source.jnt_type[0] != mj.mjtJoint.mjJNT_FREE
            or np.count_nonzero(source.jnt_type == mj.mjtJoint.mjJNT_FREE) != 1
            or np.any(source.actuator_trntype != mj.mjtTrn.mjTRN_SITE)
            or converted.nq != source.nq or converted.nv != source.nv or converted.nu != source.nu
            or converted.njnt != source.njnt
            or converted.nbody != source.nbody or converted.nsite != source.nsite
            or converted.nsensor
            or source.neq or source.ntendon or source.na):
        raise ValueError("Expected a single free-root vehicle with direct site actuators")
    for key in ("body_mass", "body_ipos", "body_parentid", "body_pos", "jnt_type",
                "jnt_bodyid", "jnt_qposadr", "jnt_dofadr", "jnt_pos", "jnt_axis",
                "dof_armature", "dof_damping", "actuator_gear", "actuator_ctrlrange",
                "actuator_ctrllimited", "actuator_trntype", "actuator_gaintype", "actuator_biastype",
                "actuator_dyntype", "actuator_gainprm", "actuator_biasprm", "actuator_forcerange",
                "actuator_forcelimited", "site_bodyid", "site_pos"):
        match(key, getattr(source, key), getattr(converted, key))
    for i in range(1, source.nbody):
        name = source.body(i).name
        if not name or not converted.body(i).name.endswith("_" + name):
            raise ValueError(f"Newton body order changed at {i}")
        match("body orientation", _rotation(mj, source.body_quat[i]), _rotation(mj, converted.body_quat[i]))
        def inertia(model):
            r = _rotation(mj, model.body_iquat[i])
            return (r * model.body_inertia[i]) @ r.T
        match("body inertia", inertia(source), inertia(converted))
    for i in range(source.njnt):
        name = source.joint(i).name
        if name and not converted.joint(i).name.endswith("_" + name):
            raise ValueError(f"Newton joint order changed at {i}")
    for i in range(source.nsite):
        # Newton qualifies names and appends a numeric suffix.
        name = converted.site(i).name.rsplit("/", 1)[-1].rsplit("_", 1)[0]
        if name != source.site(i).name:
            raise ValueError(f"Newton site order changed at {i}")
        match(name, _rotation(mj, source.site_quat[i]), _rotation(mj, converted.site_quat[i]))
    match("actuator sites", source.actuator_trnid[:, 0], converted.actuator_trnid[:, 0])
    match("actuator reference sites", source.actuator_trnid[:, 1], converted.actuator_trnid[:, 1])
    mask = (source.geom_contype != 0) | (source.geom_conaffinity != 0)
    for key in ("geom_contype", "geom_conaffinity", "geom_type", "geom_bodyid", "geom_pos"):
        match(key, getattr(source, key)[mask], getattr(converted, key))
    # Some importers fill unused primitive size slots with repeated values.
    for i, kind in enumerate(converted.geom_type):
        # MuJoCo planes collide infinitely. Their sizes are rendering extents
        # and grid spacing. Type, body, mask, position and rotation still match.
        if kind == mj.mjtGeom.mjGEOM_PLANE:
            continue
        columns = (1 if kind == mj.mjtGeom.mjGEOM_SPHERE else
                   2 if (kind == mj.mjtGeom.mjGEOM_CYLINDER or kind == mj.mjtGeom.mjGEOM_CAPSULE) else 3)
        match("collision dimensions", source.geom_size[mask][i, :columns], converted.geom_size[i, :columns])
    for a, b in zip(source.geom_quat[mask], converted.geom_quat, strict=True):
        match("collision orientation", _rotation(mj, a), _rotation(mj, b))
    match("gravity", source.opt.gravity, converted.opt.gravity)


def _site_solver_type(base):
    """Specialize only the control push of the pinned Newton 1.9 CPU solver."""
    class DirectSiteSolver(base):
        _direct = None

        def bind_direct(self, state, control, forces, commands):
            # Verify the actual Newton mapping with distinct float32 inputs.
            # No integration takes place, and all probe loads are then cleared.
            data = self.mj_data
            forces[:] = np.arange(1, forces.size + 1).reshape(forces.shape)
            commands[:] = np.arange(1, commands.size + 1)
            try:
                super()._apply_mjc_control(self.model, state, control, data)
                if (np.array_equal(data.ctrl, commands)
                        and np.array_equal(data.xfrc_applied[1:], forces)
                        and not data.xfrc_applied[0].any() and not data.qfrc_applied.any()):
                    self._direct = state, control, forces, commands, control.joint_f.numpy()
            finally:
                forces.fill(0)
                commands.fill(0)
                data.xfrc_applied.fill(0)
                data.qfrc_applied.fill(0)
                data.ctrl.fill(0)

        def _apply_mjc_control(self, model, state, control, mj_data):
            # Only our fixed state/control pair uses direct sites and Cartesian
            # COM loads. Keep upstream handling for all other Newton inputs.
            direct = self._direct
            if (direct is None or model is not self.model or mj_data is not self.mj_data
                    or state is not direct[0] or control is not direct[1] or direct[4].any()):
                return super()._apply_mjc_control(model, state, control, mj_data)
            mj_data.xfrc_applied[0].fill(0)
            mj_data.xfrc_applied[1:] = direct[2]
            mj_data.ctrl[:] = direct[3]
            mj_data.qfrc_applied.fill(0)

    return DirectSiteSolver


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
        hull_name = model.body(1).name if model.nbody > 1 else ""
        if not hull_name or not builder.body_label or not builder.body_label[0].endswith("/" + hull_name):
            raise ValueError("The first Newton body must match the named root vehicle body")
        rigid = builder.finalize(device="cpu")
        solver_type = _site_solver_type(SolverMuJoCo) if newton.__version__ == "1.9.0" else SolverMuJoCo
        self.solver = solver_type(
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
        if solver_type is not SolverMuJoCo:
            self.solver.bind_direct(self.src, self.ctrl, self.forces, self.control)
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
