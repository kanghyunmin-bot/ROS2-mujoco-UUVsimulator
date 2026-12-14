"""Device-side ideal sensor stimuli for one free-joint MJWarp world.

Sensor noise, sampling and transport remain on the existing host path.
"""
import numpy as np
import mujoco as mj
import warp as wp


@wp.kernel
def _mounts(q: wp.array2d(dtype=float), v: wp.array2d(dtype=float), a: wp.array2d(dtype=float),
            qi: int, vi: int, imu: wp.vec3, dvl: wp.vec3, bar: wp.vec3, gravity: wp.vec3,
            output: wp.array(dtype=float)):
    pos = wp.vec3(q[0, qi], q[0, qi+1], q[0, qi+2])
    quat = wp.normalize(wp.quat(q[0,qi+4],q[0,qi+5],q[0,qi+6],q[0,qi+3]))
    vel = wp.vec3(v[0,vi],v[0,vi+1],v[0,vi+2])
    omega = wp.vec3(v[0,vi+3],v[0,vi+4],v[0,vi+5])
    accel = wp.vec3(a[0,vi],a[0,vi+1],a[0,vi+2])
    alpha = wp.vec3(a[0,vi+3],a[0,vi+4],a[0,vi+5])
    inverse = wp.quat_inverse(quat)
    specific = wp.quat_rotate(inverse,accel-gravity) + wp.cross(alpha,imu) + wp.cross(omega,wp.cross(omega,imu))
    velocity = wp.quat_rotate(inverse,vel) + wp.cross(omega,dvl)
    position = pos + wp.quat_rotate(quat,bar)
    bar_velocity = vel + wp.quat_rotate(quat,wp.cross(omega,bar))
    for i in range(3):
        output[47+i] = specific[i]
        output[50+i] = velocity[i]
        output[53+i] = position[i]
        output[56+i] = bar_velocity[i]


class WarpMounts:
    """Compute IMU, DVL and Bar30 ideal inputs in a device output buffer."""

    def __init__(self, model, device):
        hull = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'base_link')
        sites = [mj.mj_name2id(model,mj.mjtObj.mjOBJ_SITE,name)
                 for name in ('imu_site','dvl_site','bar30_site')]
        if hull < 0 or model.body_jntnum[hull] != 1 or any(i < 0 or model.site_bodyid[i] != hull for i in sites):
            raise ValueError('Sensor mounts require a single free base_link and three rigid sites')
        joint = model.body_jntadr[hull]
        if model.jnt_type[joint] != mj.mjtJoint.mjJNT_FREE:
            raise ValueError('Sensor mounts require a free joint')
        offsets = model.site_pos[sites]
        if not np.isfinite(offsets).all() or not np.isfinite(model.opt.gravity).all():
            raise ValueError('Sensor mount offsets and gravity must be finite')
        self.device = wp.get_device(device)
        self.qi, self.vi = int(model.jnt_qposadr[joint]), int(model.jnt_dofadr[joint])
        self.imu, self.dvl, self.bar = [wp.vec3(*v) for v in offsets]
        self.gravity = wp.vec3(*model.opt.gravity)

    def launch(self, data, output):
        """Write 12 ideal stimuli at output indices 47 through 58 on the device."""
        if output.ndim != 1 or output.dtype != wp.float32 or output.shape[0] < 59 or output.device != self.device:
            raise ValueError('Expected a device buffer of at least 59 floats')
        if data.qpos.device != self.device or data.qvel.device != self.device or data.qacc.device != self.device:
            raise ValueError('Sensor state and output must reside on the same device')
        if (data.qpos.ndim != 2 or data.qvel.ndim != 2 or data.qacc.ndim != 2
                or data.qpos.shape[0] != 1 or data.qvel.shape[0] != 1 or data.qacc.shape[0] != 1
                or data.qpos.shape[1] < self.qi + 7 or data.qvel.shape[1] < self.vi + 6
                or data.qacc.shape[1] < self.vi + 6):
            raise ValueError('Expected one world with a complete free-joint state')
        wp.launch(_mounts,dim=1,device=self.device,inputs=[data.qpos,data.qvel,data.qacc,self.qi,self.vi,
                  self.imu,self.dvl,self.bar,self.gravity,output])
