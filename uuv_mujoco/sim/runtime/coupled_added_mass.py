"""Same-step full-matrix loads for a fully immersed, unconstrained CPU plant."""

from __future__ import annotations

import mujoco as mj
import numpy as np

from physics.hull import inertia_diagnostics


def prepare_matrix_feedback(runtime):
    """Validate the selected reaction path once, outside the integration loop."""
    hyd = runtime.hydrodynamics
    fluid = hyd.full_matrix_hydrodynamics
    if not fluid.active:
        return None
    model, body = runtime.model, runtime.base_id
    cfg = fluid.config
    if cfg.added_mass_feedback == "previous_step":
        if np.any(cfg.added_mass_6x6):
            # Use the root alone as a conservative lower bound on dry inertia.
            # The off-diagonal terms can destabilize individually safe axes.
            rotation = np.empty(9)
            mj.mju_quat2Mat(rotation, model.body_iquat[body])
            axes = rotation.reshape(3, 3)
            rigid = np.eye(6)
            rigid[:3, :3] *= model.body_mass[body]
            rigid[3:, 3:] = (axes * model.body_inertia[body]) @ axes.T
            _, radius = inertia_diagnostics(rigid, cfg.added_mass_6x6)
            if radius >= 1. - 1.e-12:
                raise ValueError(
                    f"Full-matrix added-mass feedback is nondecaying (radius {radius:.6g}). "
                    "For fully submerged free motion select added_mass_feedback=coupled."
                )
        return None
    if hyd.current_field_runtime.field.config.active or hyd.free_surface.active:
        raise ValueError("Coupled added mass requires a steady uniform current and flat surface")
    if (model.nu != 6 or model.body_jntnum[body] != 1
            or model.jnt_type[model.body_jntadr[body]] != mj.mjtJoint.mjJNT_FREE
            or np.linalg.norm(model.body_iquat[body, 1:]) > 1.e-12):
        raise ValueError(
            "Coupled added mass requires the Standard six-channel free root "
            "with aligned inertial axes"
        )
    return CoupledAddedMass(model, body, fluid)


class CoupledAddedMass:
    """Project the current dry dynamics without changing or advancing the plant."""

    def __init__(self, model, body, fluid):
        self.model = model
        self.body = body
        self.fluid = fluid
        self.scratch = mj.MjData(model)
        self.jacobian = np.empty((6, model.nv))
        self.jacobian_dot = np.empty_like(self.jacobian)
        self.mobility = np.empty_like(self.jacobian)

    def wrench(self, data, rotation, velocity, immersion):
        if not np.isclose(immersion, 1., rtol=0., atol=1.e-10):
            raise ValueError("Coupled added mass requires full immersion")
        m, d, body = self.model, self.scratch, self.body
        mj.mj_copyState(m, data, d, mj.mjtState.mjSTATE_INTEGRATION)
        mj.mj_fwdPosition(m, d)
        if d.ncon or d.nefc:
            raise ValueError("Coupled added mass cannot be used with contact or active constraints")
        mj.mj_fwdVelocity(m, d)
        mj.mj_fwdActuation(m, d)
        mj.mj_fwdAcceleration(m, d)

        # The COM Jacobian includes the root offset and child inertias enter
        # through the generalized mass solve. Both force and moment are local.
        jac, dot = self.jacobian, self.jacobian_dot
        mj.mj_jacBodyCom(m, d, jac[:3], jac[3:], body)
        mj.mj_jacDot(m, d, dot[:3], dot[3:], d.xipos[body], body)
        acceleration = jac @ d.qacc_smooth + dot @ d.qvel
        acceleration[:3] = rotation.T @ acceleration[:3] - np.cross(velocity[3:], velocity[:3])
        acceleration[3:] = rotation.T @ acceleration[3:]
        jac[:3] = rotation.T @ jac[:3]
        jac[3:] = rotation.T @ jac[3:]
        mj.mj_solveM(m, d, self.mobility, jac)
        inverse = jac @ self.mobility.T
        return self.fluid.coupled_wrench_body(velocity, acceleration, inverse)
