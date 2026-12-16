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
    """Specialize the fixed-state CPU path of the pinned Newton 1.9 solver."""
    class DirectSiteSolver(base):
        _direct = None
        _state_cache = None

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

        def bind_state_cache(self, state_in, state_out):
            """Prepare fixed-buffer Newton 1.9 conversion and kinematics launches."""
            import warp as wp

            if wp.__version__ != "1.20.1":
                return
            from newton._src.solvers.mujoco.solver_mujoco import (
                convert_mj_coords_to_warp_kernel,
                convert_warp_coords_to_mj_kernel,
            )
            from newton._src.sim.articulation import eval_articulation_fk
            from newton._src.sim.enums import BodyFlags

            model = self.model
            data = self.mj_data
            if (self._direct is None or not model.device.is_cpu
                    or wp._src.context.runtime.tape is not None
                    or wp._src.context._get_apic_capture_for_device(model.device) is not None
                    or model.world_count != 1 or model.requires_grad or model.articulation_count == 0
                    or self._particle_qpos_adr.shape[0] or self._jnt_mocap is not None
                    or self._mocap_geoms is not None or self._mocap_twist is not None
                    or self._total_unmapped_joint_coords != 0
                    or self.mj_q_start.shape[0] != model.joint_count
                    or model.joint_coord_count != len(data.qpos)
                    or model.joint_dof_count != len(data.qvel)):
                return
            if any(getattr(array, "requires_grad", False) for array in
                   (state_in.joint_q, state_in.joint_qd, state_out.joint_q, state_out.joint_qd,
                    state_out.body_q, state_out.body_qd)):
                return
            qpos = wp.empty((1, len(data.qpos)), dtype=wp.float32, device=model.device)
            qvel = wp.empty((1, len(data.qvel)), dtype=wp.float32, device=model.device)
            attrs = getattr(model, "mujoco", None)
            dof_ref = getattr(attrs, "dof_ref", None) if attrs is not None else None
            push_inputs = [state_in.joint_q, state_in.joint_qd, None, model.joint_count,
                           model.joint_type, model.joint_q_start, model.joint_qd_start,
                           model.joint_dof_dim, model.joint_child, model.joint_X_p, model.joint_X_c,
                           model.joint_axis, model.body_com, dof_ref, self.mj_q_start, self.mj_qd_start,
                           None, True]
            pull_inputs = [qpos, qvel, model.joint_count, model.joint_type, model.joint_q_start,
                           model.joint_qd_start, model.joint_dof_dim, model.joint_child,
                           model.joint_X_p, model.joint_X_c, model.body_com, dof_ref, model.body_flags,
                           state_in.joint_q, state_in.joint_qd, self.mj_q_start, self.mj_qd_start]
            push = wp.launch(convert_warp_coords_to_mj_kernel, dim=(1, model.joint_count),
                             inputs=push_inputs, outputs=[qpos, qvel, None, None, None, None],
                             device=model.device, record_cmd=True)
            pull = wp.launch(convert_mj_coords_to_warp_kernel, dim=(1, model.joint_count),
                             inputs=pull_inputs, outputs=[state_out.joint_q, state_out.joint_qd],
                             device=model.device, record_cmd=True)
            fk = wp.launch(
                eval_articulation_fk, dim=model.articulation_count,
                inputs=[model.articulation_start, model.articulation_end, model._fk_joint_order,
                        model.articulation_count, None, None, model.joint_articulation,
                        state_out.joint_q, state_out.joint_qd, model.joint_q_start, model.joint_qd_start,
                        model.joint_type, model.joint_parent, model.joint_child, model.joint_X_p,
                        model.joint_X_c, model.joint_axis, model.joint_dof_dim, model.body_com,
                        model.body_flags, BodyFlags.ALL, None],
                outputs=[state_out.body_q, state_out.body_qd], device=model.device,
                block_dim=16 if model.max_joints_per_articulation <= 4 else 8, record_cmd=True,
            )
            arrays = (model.joint_type, model.joint_q_start, model.joint_qd_start, model.joint_dof_dim,
                      model.joint_child, model.joint_X_p, model.joint_X_c, model.joint_axis, model.body_com,
                      dof_ref, model.body_flags, self.mj_q_start, self.mj_qd_start,
                      state_in.joint_q, state_in.joint_qd, state_out.joint_q, state_out.joint_qd,
                      state_out.body_q, state_out.body_qd, model.articulation_start, model.articulation_end,
                      model._fk_joint_order, model.joint_articulation, model.joint_parent)
            self._state_cache = (state_in, state_out, data, arrays, qpos, qvel,
                                 qpos.numpy()[0], qvel.numpy()[0], push, pull, fk,
                                 model.articulation_count, model.max_joints_per_articulation)

        def _state_cache_valid(self, model, data):
            """Recheck bound arguments and opt out for autodiff or unsupported modes."""
            import warp as wp

            cache = self._state_cache
            if (cache is None or model is not self.model or data is not cache[2]
                    or self._direct is None or self._direct[4].any()
                    or not self.use_mujoco_cpu or not model.device.is_cpu
                    or model.world_count != 1 or model.requires_grad
                    or model.articulation_count != cache[11]
                    or model.max_joints_per_articulation != cache[12]
                    or self._total_unmapped_joint_coords != 0
                    or self.mj_q_start.shape[0] != model.joint_count
                    or model.joint_coord_count != len(data.qpos)
                    or model.joint_dof_count != len(data.qvel)
                    or self._particle_qpos_adr.shape[0] or self._jnt_mocap is not None
                    or self._mocap_geoms is not None or self._mocap_twist is not None
                    or wp._src.context.runtime.tape is not None
                    or wp._src.context._get_apic_capture_for_device(model.device) is not None):
                return False
            a, b = cache[0], cache[1]
            attrs = getattr(model, "mujoco", None)
            dof_ref = getattr(attrs, "dof_ref", None) if attrs is not None else None
            current = (model.joint_type, model.joint_q_start, model.joint_qd_start, model.joint_dof_dim,
                       model.joint_child, model.joint_X_p, model.joint_X_c, model.joint_axis, model.body_com,
                       dof_ref, model.body_flags, self.mj_q_start, self.mj_qd_start,
                       a.joint_q, a.joint_qd, b.joint_q, b.joint_qd, b.body_q, b.body_qd,
                       model.articulation_start, model.articulation_end, model._fk_joint_order,
                       model.joint_articulation, model.joint_parent)
            return (all(left is right for left, right in zip(current, cache[3], strict=True))
                    and not any(getattr(array, "requires_grad", False) for array in current if array is not None))

        def _update_mjc_data(self, mj_data, model, state=None, world_mask=None, write_state=True):
            cache = self._state_cache
            if (cache is None or state is not cache[0] or world_mask is not None or not write_state
                    or not self._state_cache_valid(model, mj_data)):
                return super()._update_mjc_data(mj_data, model, state, world_mask, write_state)
            cache[8].launch()
            mj_data.qpos[:] = cache[6]
            mj_data.qvel[:] = cache[7]

        def _update_newton_state(self, model, state, mj_data, state_prev, observables=None):
            cache = self._state_cache
            if (cache is None or state is not cache[1] or state_prev is not cache[0] or observables is not None
                    or not self._state_cache_valid(model, mj_data)):
                return super()._update_newton_state(model, state, mj_data, state_prev, observables)
            cache[6][:] = mj_data.qpos
            cache[7][:] = mj_data.qvel
            cache[9].launch()
            cache[10].launch()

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

    _tick_time = None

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
            self.solver.bind_state_cache(self.src, self.dst)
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
        if self._tick_time is not None:
            data.time = self._tick_time(data.time)
        # Update transforms, contact count and velocities for the existing loads,
        # renderer and ray queries. No second acceleration solve or integration.
        mj.mj_fwdPosition(model, data)
        mj.mj_fwdVelocity(model, data)
