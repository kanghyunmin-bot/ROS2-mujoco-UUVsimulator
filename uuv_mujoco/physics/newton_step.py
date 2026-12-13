"""Newton CPU rigid-body integrator for the single BlueROV2 free joint."""
import numpy as np


def _cross(a, b):
    # The hot loop always handles exactly one pair of three-vectors.
    return np.array((a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]))


class NewtonStep:
    """Advance one hull in Newton using the existing actuator and fluid wrenches.

    MuJoCo supplies site kinematics, actuator forces, collision constraints and
    the render scene. Newton alone advances the free body. Rotor display joints
    are kinematic. The state boundary uses world COM velocities and torques.
    """

    def __init__(self, mj, model):
        import newton
        import warp as wp

        self.mj = mj
        self.model = model
        self.bid = b = model.body("base_link").id
        if (model.nv != 12 or model.nu != 6 or model.body_dofadr[b] != 0
                or model.jnt_type[0] != mj.mjtJoint.mjJNT_FREE
                or not np.allclose(model.body_iquat[b], [1, 0, 0, 0])
                or np.any(model.dof_armature[:6])
                or not np.allclose(model.opt.gravity[:2], 0)
                or any(not model.joint(i).name.startswith("prop_") for i in range(1, model.njnt))):
            raise ValueError("NewtonStep requires the standard six-thruster BlueROV2 inertial layout")
        # The hydrostatics use the entire subtree. Omitting even the six
        # display rotors creates a continual upward force at neutral trim.
        rotors = np.flatnonzero(model.body_parentid == b)
        if (len(rotors) != 6 or not np.allclose(model.body_ipos[rotors], 0.)
                or not np.allclose(model.body_inertia[rotors], model.body_inertia[rotors, :1],
                                   rtol=1e-6, atol=1e-14)):
            raise ValueError("Expected centered, isotropic display rotors")
        mass = float(model.body_subtreemass[b])
        masses = model.body_mass[rotors]
        self.hull_com = model.body_ipos[b].copy()
        self.com = (model.body_mass[b]*self.hull_com + masses @ model.body_pos[rotors])/mass
        inertia = np.diag(model.body_inertia[b] + model.body_inertia[rotors].sum(axis=0))
        for m, pos in [(model.body_mass[b], self.hull_com), *zip(masses, model.body_pos[rotors])]:
            dr = pos - self.com
            inertia += m*((dr @ dr)*np.eye(3)-np.outer(dr, dr))
        self.lever = self.hull_com - self.com
        builder = newton.ModelBuilder(gravity=tuple(model.opt.gravity))
        builder.add_body(mass=mass, com=wp.vec3(*self.com),
                         inertia=wp.mat33(*inertia.ravel()),
                         label="base_link", lock_inertia=True)
        self.rigid = builder.finalize(device="cpu")
        self.solver = newton.solvers.SolverSemiImplicit(self.rigid, angular_damping=0.0)
        self.src, self.dst = self.rigid.state(), self.rigid.state()
        self.control = self.rigid.control()
        self.pose = self.src.body_q.numpy()[0]
        self.velocity = self.src.body_qd.numpy()[0]
        self.wrench = self.src.body_f.numpy()[0]
        self.out_pose = self.dst.body_q.numpy()[0]
        self.out_velocity = self.dst.body_qd.numpy()[0]
        self.rot_next = np.empty(9)
        self.pose[:] = (0, 0, 0, 0, 0, 0, 1)
        self.solver.step(self.src, self.dst, self.control, None, model.opt.timestep)
        print("[physics] Newton SolverSemiImplicit CPU, MuJoCo contacts, independent sensor inputs", flush=True)

    def __getattr__(self, name):
        return getattr(self.mj, name)

    def mj_step(self, model, data):
        """Integrate once with no secondary MuJoCo time advance."""
        if model is not self.model:
            raise ValueError("Newton adapter belongs to another scene")
        dt, b = model.opt.timestep, self.bid
        self.mj.mj_forward(model, data)
        R = data.xmat[b].reshape(3, 3)
        r = R @ self.com
        # Use a local translation origin to preserve sub-mm increments in fp32.
        self.pose[:3] = 0.
        self.pose[3:6] = data.qpos[4:7]
        self.pose[6] = data.qpos[3]
        self.velocity[3:] = R @ data.qvel[3:6]
        self.velocity[:3] = data.qvel[:3] + _cross(self.velocity[3:], r)
        f = (data.qfrc_actuator[:6] + data.qfrc_applied[:6]
             + data.qfrc_passive[:6] + data.qfrc_constraint[:6])
        self.wrench[:3] = f[:3] + data.xfrc_applied[b, :3]
        self.wrench[3:] = (R @ f[3:] - _cross(r, f[:3]) + data.xfrc_applied[b, 3:]
                           + _cross(R @ self.lever, data.xfrc_applied[b, :3]))
        self.solver.step(self.src, self.dst, self.control, None, dt)
        data.qpos[:3] += self.out_pose[:3]
        data.qpos[3] = self.out_pose[6]
        data.qpos[4:7] = self.out_pose[3:6]
        self.mj.mju_normalize4(data.qpos[3:7])
        self.mj.mju_quat2Mat(self.rot_next, data.qpos[3:7])
        rot = self.rot_next.reshape(3, 3)
        linear = self.out_velocity[:3] - _cross(self.out_velocity[3:], rot @ self.com)
        angular = rot.T @ self.out_velocity[3:]
        # Acceleration belongs to the integrating solver, including contacts.
        data.qacc[:3] = (linear - data.qvel[:3]) / dt
        data.qacc[3:6] = (angular - data.qvel[3:6]) / dt
        data.qvel[:3] = linear
        data.qvel[3:6] = angular
        data.time += dt
