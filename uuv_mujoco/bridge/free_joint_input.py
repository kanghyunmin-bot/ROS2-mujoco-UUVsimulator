"""Normalize a free-joint plant and maintain a separate acoustic query scene."""

import mujoco as mj
import numpy as np

from .rigid_sensors import BodyMotion, MountInputs, SensorMounts
from .ros2_math_quat import quat_wxyz_to_rotmat


class FreeJointInput:
    """Read one synchronized pose, twist and acceleration without MJCF sensor channels."""

    def __init__(self, owner):
        model, hull = owner.model, owner._base_id
        if not (owner._imu_sensor_model_enabled and owner._bar30_sensor_model_enabled
                and owner._dvl_sensor_model_enabled):
            raise ValueError("Native operation requires the modeled IMU, Bar30 and A50")
        sites = (owner._imu_site_id, owner._dvl_site_id, owner._bar30_site_id)
        if hull < 0 or model.body_jntnum[hull] != 1:
            raise ValueError("Modeled sensors require a free base_link")
        joint = model.body_jntadr[hull]
        if model.jnt_type[joint] != mj.mjtJoint.mjJNT_FREE:
            raise ValueError("Modeled sensors require a free base_link")
        if any(i < 0 or model.site_bodyid[i] != hull for i in sites):
            raise ValueError("Mount imu_site, dvl_site and bar30_site on base_link")
        if owner._ping360 is not None:
            sonar = owner._ping360.site_id
            if sonar < 0 or model.site_bodyid[sonar] != hull:
                raise ValueError("Enabled Ping360 requires a hull mount")
        self.q = int(model.jnt_qposadr[joint])
        self.v = int(model.jnt_dofadr[joint])
        offsets = model.site_pos[list(sites)].copy()
        if not np.isfinite(offsets).all():
            raise ValueError("Invalid sensor mount offset")
        offsets.flags.writeable = False
        self.mounts = SensorMounts(*offsets)
        self.device_sample = None
        self._device_sample_started = False
        self.model = model
        self.scene = mj.MjData(model)
        # A50 axes come from the actual mount. Apply the optional trim only once.
        dvl_to_body = quat_wxyz_to_rotmat(model.site_quat[owner._dvl_site_id])
        owner._dvl_body_frd_to_dvl_frd = (
            owner._dvl_body_frd_to_dvl_frd @ dvl_to_body.T @ owner._bmj_to_frd.T
        )
        print(f"[sensor] Body motion and hull mounts, MJCF channels={model.nsensor} (unused)", flush=True)

    def capture(self, data):
        """Copy the integrator's free state at a sensor tick without advancing physics."""
        q = data.qpos[self.q:self.q+7]
        v = data.qvel[self.v:self.v+6]
        a = data.qacc[self.v:self.v+6]
        motion = BodyMotion(
            float(data.time), q[:3], q[3:], v[:3], v[3:], a[:3], a[3:], self.model.opt.gravity,
        )
        if self.device_sample is None:
            return self.mounts.observe(motion)
        # The hook owns clock matching. It returns None if no matching device
        # sample exists. Only the initial unstepped observation may fall back.
        sample = self.device_sample(motion.time_s)
        if sample is None:
            if self._device_sample_started:
                raise ValueError("Missing or stale device sensor sample")
            return self.mounts.observe(motion)
        sample = np.asarray(sample, dtype=np.float64)
        if sample.shape != (12,) or not np.isfinite(sample).all():
            raise ValueError("Invalid device sensor sample")
        sample = sample.copy()
        self._device_sample_started = True
        return MountInputs(motion, quat_wxyz_to_rotmat(motion.quaternion_wxyz), motion.omega_body,
                           sample[:3], sample[3:6], sample[6:9], sample[9:12])

    def geometry(self, data):
        """Update acoustic ray geometry at the current pose, leaving the plant untouched."""
        scene = self._freeze_pose(data)
        mj.mj_fwdPosition(self.model, scene)
        return scene

    def _freeze_pose(self, data):
        """Copy the exact pose now. Ray preparation may run on the next tick."""
        scene = self.scene
        scene.time = data.time
        scene.qpos[:] = data.qpos
        scene.mocap_pos[:] = data.mocap_pos
        scene.mocap_quat[:] = data.mocap_quat
        return scene
