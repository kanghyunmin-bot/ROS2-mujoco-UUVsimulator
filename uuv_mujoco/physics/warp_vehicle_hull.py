"""Device-resident hull wrench for the CPU diagonal single-CoB model.

The input Newton twist is world linear velocity at the COM followed by world
angular velocity. The output is a world wrench at that same COM. Gravity and
site actuator forces belong to the rigid solver and are not applied here.
"""

import numpy as np
import warp as wp


@wp.func
def _wet(depth: float, half_height: float, linear: int):
    h = wp.max(half_height, 1.0e-6)
    t = wp.clamp(depth / h, -1.0, 1.0)
    if linear != 0:
        return 0.5 + 0.5 * t
    return 0.5 + 0.75 * t - 0.25 * t * t * t


@wp.kernel
def _hull_load(
    ids: wp.array(dtype=int), poses: wp.array(dtype=wp.transform),
    twists: wp.array(dtype=wp.spatial_vector), body_f: wp.array(dtype=wp.spatial_vector),
    currents: wp.array(dtype=wp.vec3), reaction: wp.array(dtype=wp.vec3),
    fractions: wp.array(dtype=float), centroids: wp.array(dtype=wp.vec3),
    coeff: wp.array(dtype=float), reference: wp.vec3, cob_offset: wp.vec3,
    displacement_center: wp.vec3, surface: float, half_height: float, linear: int,
    slope: float, blend: float, lift: float, torque_scale: float, heave_scale: float,
    surface_heave: float, yaw_asymmetry: float, use_geometry: int,
):
    i = wp.tid()
    h = ids[i]
    pose = poses[h]
    p = wp.transform_get_translation(pose)
    q = wp.transform_get_rotation(pose)
    com = p + wp.quat_rotate(q, reference)
    vworld = wp.spatial_top(twists[h]) - currents[i]
    velocity = wp.quat_rotate_inv(q, vworld)
    angular = wp.quat_rotate_inv(q, wp.spatial_bottom(twists[h]))
    wet = float(0.0)
    buoyancy_wet = float(0.0)
    point = wp.vec3()
    cob = p + wp.quat_rotate(q, cob_offset)
    if use_geometry != 0:
        wet = fractions[i]
        buoyancy_wet = wet
        point = cob + centroids[i] - (p + wp.quat_rotate(q, displacement_center))
    else:
        depth = surface - p[2]
        wet = _wet(depth, half_height, linear)
        buoyancy_wet = _wet(depth * slope, half_height, linear)
        fractions[i] = wet
        point = com + (cob - com) * (blend * buoyancy_wet)
    force_body = wp.vec3()
    torque_body = wp.vec3()
    for axis in range(3):
        lv = velocity[axis]
        ld = coeff[axis]
        qd = coeff[6 + axis]
        if lv < 0.0:
            ld = coeff[12 + axis]
            qd = coeff[15 + axis]
        if axis == 2:
            ld = ld * heave_scale
            qd = qd * heave_scale
        force_body[axis] = -(ld + qd * wp.abs(lv)) * lv * wet
        av = angular[axis]
        ad = coeff[3 + axis]
        if axis == 2:
            ad = ad * (1.0 - wp.sign(av) * yaw_asymmetry)
        torque_body[axis] = -(ad + coeff[9 + axis] * wp.abs(av)) * av * wet
    buoy = wp.vec3(0.0, 0.0, lift * buoyancy_wet)
    force = wp.quat_rotate(q, force_body) + buoy
    if surface_heave > 1.0e-9:
        force = force + wp.vec3(0.0, 0.0, -surface_heave * wp.max(0.0, 4.0 * wet * (1.0 - wet)) * vworld[2])
    lever = point - com
    buoy_torque = wp.vec3()
    if wp.abs(torque_scale) > 1.0e-9:
        buoy_torque = wp.vec3(lever[1] * buoy[2] * torque_scale, -lever[0] * buoy[2] * torque_scale, 0.0)
    torque = wp.quat_rotate(q, torque_body) + buoy_torque + reaction[i]
    body_f[h] = body_f[h] + wp.spatial_vector(force, torque)


@wp.kernel
def _added_mass_load(ids: wp.array(dtype=int), poses: wp.array(dtype=wp.transform),
                     twists: wp.array(dtype=wp.spatial_vector), body_f: wp.array(dtype=wp.spatial_vector),
                     currents: wp.array(dtype=wp.vec3), fractions: wp.array(dtype=float),
                     added: wp.array(dtype=wp.float64), previous: wp.array(dtype=wp.spatial_vectord),
                     elapsed: wp.array(dtype=wp.float64)):
    i = wp.tid()
    h = ids[i]
    q = wp.transform_get_rotation(poses[h])
    v = wp.vec3d(wp.quat_rotate_inv(q, wp.spatial_top(twists[h]) - currents[i]))
    w = wp.vec3d(wp.quat_rotate_inv(q, wp.spatial_bottom(twists[h])))
    nu = wp.spatial_vectord(v[0], v[1], v[2], w[0], w[1], w[2])
    acc = wp.spatial_vectord()
    if elapsed[i] > wp.float64(0.0):
        acc = (nu - previous[i]) / elapsed[i]
    previous[i] = nu
    a = wp.vec3d(added[0] * v[0], added[1] * v[1], added[2] * v[2])
    b = wp.vec3d(added[3] * w[0], added[4] * w[1], added[5] * w[2])
    force = wp.cross(a, w) - wp.vec3d(added[0] * acc[0], added[1] * acc[1], added[2] * acc[2])
    torque = (wp.cross(a, v) + wp.cross(b, w)
              - wp.vec3d(added[3] * acc[3], added[4] * acc[4], added[5] * acc[5]))
    wet = fractions[i]
    body_f[h] = body_f[h] + wp.spatial_vector(wp.quat_rotate(q, wp.vec3(force)) * wet,
                                              wp.quat_rotate(q, wp.vec3(torque)) * wet)


class WarpVehicleHull:
    """Add supported CPU-model hull loads on one Warp device per Newton world.

    ``currents`` contains one constant world-frame velocity per vehicle. The
    caller may update that persistent device array between graph replays.
    Unsupported CPU model features fail at construction rather than disappearing.
    """

    def __init__(self, runtime, hull_ids, device):
        ids = np.asarray(hull_ids)
        if (ids.ndim != 1 or not len(ids) or ids.dtype.kind not in "iu" or np.any(ids < 0)
                or np.any(ids > np.iinfo(np.int32).max) or len(np.unique(ids)) != len(ids)):
            raise ValueError("hull_ids must be distinct nonnegative integers")
        self.device = wp.get_device(device)
        self.count = len(ids)
        self.ids = wp.array(ids.astype(np.int32), dtype=int, device=self.device)
        hyd, hs = runtime.hydrodynamics, runtime.hydrostatic
        if not runtime.use_custom_hydrodynamics:
            raise ValueError("Warp hull requires custom hydrodynamics")
        if runtime.model.opt.density or runtime.model.opt.viscosity:
            raise ValueError("Warp hull requires native fluid forces disabled")
        unsupported = []
        for key in ("distributed_hydrodynamics", "full_matrix_hydrodynamics", "free_surface", "state_coefficient_scaler"):
            if getattr(getattr(hyd, key, None), "active", False):
                unsupported.append(key)
        for key in ("cfd_dynamic_wrench_enabled", "residual_hydro_active", "fossen_residual_active",
                    "fossen_residual_added_mass_active"):
            if getattr(hyd, key, False):
                unsupported.append(key)
        for key in ("hydro_pitch_moment_coeff", "hydro_vertical_lift_coeff", "hydro_yawrate_heave_pos_coeff",
                    "hydro_yawrate_heave_neg_coeff", "heave_extra_damping_n_per_mps"):
            if abs(getattr(hyd, key, 0.0)) > 1e-9:
                unsupported.append(key)
        added = np.asarray(hyd.added_mass_diag, dtype=np.float64)
        if added.shape != (6,) or not np.isfinite(added).all() or np.any(added < 0):
            raise ValueError("added_mass_diag must contain six finite nonnegative coefficients")
        if np.any(added) and self.count != 1:
            unsupported.append("added mass requires one world")
        if hyd.current_field_runtime.field.config.active:
            unsupported.append("current_field")
        if hs.active_body_components or hs.active_buoyancy_points or hs.hydrostatic_restoring_active:
            unsupported.append("weighted or restoring hydrostatics")
        if unsupported:
            raise ValueError("Unsupported Warp hull features: " + ", ".join(unsupported))
        self.added_mass_active = bool(np.any(added))
        if self.added_mass_active:
            from .hull import inertia_diagnostics

            body = int(runtime.base_id)
            mass = float(runtime.model.body_mass[body])
            inertia = float(np.min(runtime.model.body_inertia[body]))
            rigid_lower_bound = np.r_[np.full(3, mass), np.full(3, inertia)]
            _, radius = inertia_diagnostics(rigid_lower_bound, added)
            if radius >= 1.0:
                raise ValueError("Added-mass feedback fails the conservative inertia stability check")
            self.added = wp.array(added, dtype=wp.float64, device=self.device)
            self.previous = wp.zeros(self.count, dtype=wp.spatial_vectord, device=self.device)
            self.elapsed = wp.zeros(self.count, dtype=wp.float64, device=self.device)
            self._elapsed_host = wp.empty(self.count, dtype=wp.float64, device="cpu", pinned=self.device.is_cuda)
            self._elapsed_view = self._elapsed_host.numpy()
            self._interval_ready = False
            self.launch = self._launch_added_mass
        if hs.cob_site_id < 0 or runtime.model.site_bodyid[hs.cob_site_id] != runtime.base_id:
            raise ValueError("Warp hull requires a CoB site attached to the root body")
        self.reference = wp.vec3(*runtime.model.body_ipos[runtime.base_id])
        self.cob = wp.vec3(*runtime.model.site_pos[hs.cob_site_id])
        self.surface = float(runtime.water_surface_z)
        self.half_height = float(hyd.half_height)
        self.linear = int(str(hyd.buoyancy_model).strip().lower() == "linear")
        self.slope = float(hyd.buoyancy_slope_scale)
        self.blend = float(hyd.buoyancy_point_blend)
        self.lift = float(runtime.rho * runtime.gravity * hyd.neutral_volume * hyd.buoyancy_scale)
        self.torque_scale = float(hyd.cob_torque_scale)
        self.heave_scale = float(hyd.heave_damping_scale)
        self.surface_heave = float(hyd.surface_heave_damping)
        self.yaw_asymmetry = float(hyd.yaw_damping_asymmetry)
        scalar_values = (self.surface, self.half_height, self.slope, self.blend, self.lift,
                         self.torque_scale, self.heave_scale, self.surface_heave, self.yaw_asymmetry)
        if not np.isfinite(scalar_values).all():
            raise ValueError("Hull parameters must be finite")
        linear = np.asarray(hyd.linear_damping_diag, dtype=np.float32)
        quadratic = np.asarray(hyd.quadratic_damping_diag, dtype=np.float32)
        reverse = hyd.negative_velocity_damping
        negative = np.stack((linear[:3], quadratic[:3])) if reverse is None else np.asarray(reverse, dtype=np.float32)
        if linear.shape != (6,) or quadratic.shape != (6,) or negative.shape != (2, 3):
            raise ValueError("Expected six-axis and directional damping coefficients")
        coefficients = np.r_[linear, quadratic, negative[0], negative[1]]
        if not np.isfinite(coefficients).all():
            raise ValueError("Damping coefficients must be finite")
        self.coeff = wp.array(coefficients, dtype=float, device=self.device)
        current = np.asarray(hyd.current_field_runtime.field.config.base_velocity_world_mps, dtype=np.float32)
        if current.shape != (3,) or not np.isfinite(current).all():
            raise ValueError("Current must be a finite world velocity vector")
        self.currents = wp.array(np.tile(current, (self.count, 1)), dtype=wp.vec3, device=self.device)
        self.geometry = None
        geometry = getattr(hyd, "displacement_hull", None)
        self.center = wp.vec3()
        if geometry is not None:
            from .warp_displacement import WarpDisplacement
            self.geometry = WarpDisplacement(geometry, ids, self.surface, self.device)
            self.fractions = self.geometry.fractions
            self.centroids = self.geometry.centroids
            self.center = wp.vec3(*geometry.center)
        else:
            self.fractions = wp.zeros(self.count, dtype=float, device=self.device)
            self.centroids = wp.zeros(self.count, dtype=wp.vec3, device=self.device)

    def launch(self, state, reaction_world):
        """Accumulate water loads and the supplied world reaction torque."""
        if self.geometry is not None:
            self.geometry.launch(state)
        wp.launch(_hull_load, dim=self.count, device=self.device,
                  inputs=[self.ids, state.body_q, state.body_qd, state.body_f, self.currents,
                          reaction_world, self.fractions, self.centroids, self.coeff, self.reference,
                          self.cob, self.center, self.surface, self.half_height, self.linear,
                          self.slope, self.blend, self.lift, self.torque_scale, self.heave_scale,
                          self.surface_heave, self.yaw_asymmetry, int(self.geometry is not None)])

    def _launch_added_mass(self, state, reaction_world):
        if not self._interval_ready:
            raise ValueError("Added-mass history interval must be supplied before launch")
        type(self).launch(self, state, reaction_world)
        wp.launch(_added_mass_load, dim=self.count, device=self.device,
                  inputs=[self.ids, state.body_q, state.body_qd, state.body_f, self.currents,
                          self.fractions, self.added, self.previous, self.elapsed])
        self._interval_ready = False

    def set_history_interval(self, elapsed):
        """Set the next interval, with zero reseeding acceleration history.

        The caller must update the interval before every device step, including
        graph replays. Graph replay bypasses Python launch-time validation.
        """
        if self.added_mass_active:
            if not np.isfinite(elapsed) or elapsed < 0:
                raise ValueError("History interval must be finite and nonnegative")
            self._elapsed_view[0] = elapsed
            wp.copy(self.elapsed, self._elapsed_host)
            self._interval_ready = True


@wp.kernel
def _offline_added_mass_step(
    velocity: wp.array2d(dtype=wp.float64), times: wp.array(dtype=wp.float64),
    fractions: wp.array(dtype=wp.float64), releases: wp.array(dtype=wp.int32),
    dt: wp.float64, matrix: wp.array2d(dtype=wp.float64),
    previous: wp.array2d(dtype=wp.float64), previous_time: wp.array(dtype=wp.float64),
    valid: wp.array(dtype=wp.int32), output: wp.array2d(dtype=wp.float64),
):
    """Reproduce the CPU history rule on explicitly supplied relative states."""
    i = wp.tid()
    now = times[i]
    elapsed = now - previous_time[i]
    continuous = (dt > wp.float64(0.0) and valid[i] != 0 and releases[i] == 0
                  and wp.isfinite(now) and wp.isfinite(previous_time[i])
                  and elapsed > wp.float64(0.0) and elapsed <= wp.max(wp.float64(4.0) * dt, wp.float64(0.05)))
    acceleration = wp.spatial_vectord()
    nu = wp.spatial_vectord()
    momentum = wp.spatial_vectord()
    for j in range(6):
        nu[j] = velocity[i, j]
        if continuous:
            acceleration[j] = (nu[j] - previous[i, j]) / elapsed
        previous[i, j] = nu[j]
    previous_time[i] = now
    valid[i] = 1
    for row in range(6):
        for col in range(6):
            momentum[row] = momentum[row] + matrix[row, col] * nu[col]
    a = wp.vec3d(momentum[0], momentum[1], momentum[2])
    b = wp.vec3d(momentum[3], momentum[4], momentum[5])
    v = wp.vec3d(nu[0], nu[1], nu[2])
    w = wp.vec3d(nu[3], nu[4], nu[5])
    coriolis_force = wp.cross(a, w)
    coriolis_torque = wp.cross(a, v) + wp.cross(b, w)
    wet = wp.clamp(fractions[i], wp.float64(0.0), wp.float64(1.0))
    for row in range(6):
        value = wp.float64(0.0)
        for col in range(6):
            value = value - matrix[row, col] * acceleration[col]
        if row < 3:
            value = value + coriolis_force[row]
        else:
            value = value + coriolis_torque[row - 3]
        output[i, row] = wet * value


class WarpAddedMassProbe:
    """Offline-only added-mass and Coriolis comparison for prescribed states.

    This probe is not coupled to Newton or :class:`WarpVehicleHull`. The caller
    supplies body-frame water-relative velocities, time and wet fractions for
    each independent sample stream. It must explicitly signal hold releases.
    The probe evaluates only added mass and Coriolis, without the full-matrix
    model's damping or wrench limits. Contact response and force feedback
    stability are outside this probe.
    """

    def __init__(self, rigid_inertia, added_mass, count, device):
        from .hull import inertia_diagnostics

        if not isinstance(count, int) or isinstance(count, bool) or count < 1:
            raise ValueError("count must be a positive integer")
        effective, self.spectral_radius = inertia_diagnostics(rigid_inertia, added_mass)
        self.effective_inertia = effective
        matrix = np.asarray(added_mass, dtype=np.float64)
        if matrix.shape == (6,):
            matrix = np.diag(matrix)
        self.count = count
        self.device = wp.get_device(device)
        self.matrix = wp.array(matrix, dtype=wp.float64, ndim=2, device=self.device)
        self.previous = wp.zeros((count, 6), dtype=wp.float64, device=self.device)
        self.previous_time = wp.zeros(count, dtype=wp.float64, device=self.device)
        self.valid = wp.zeros(count, dtype=wp.int32, device=self.device)
        self.output = wp.zeros((count, 6), dtype=wp.float64, device=self.device)

    def launch(self, velocity, times, fractions, releases, dt):
        """Evaluate one offline step and update each independent time history.

        Arrays must have shapes ``(count, 6)``, ``(count,)``, ``(count,)``,
        and ``(count,)``. Velocities, times and fractions use float64. Releases
        is int32 and nonzero indicates a hold-release history reset.
        """
        if not np.isfinite(dt) or dt < 0:
            raise ValueError("dt must be finite and nonnegative")
        arrays = ((velocity, (self.count, 6), wp.float64), (times, (self.count,), wp.float64),
                  (fractions, (self.count,), wp.float64), (releases, (self.count,), wp.int32))
        for value, shape, dtype in arrays:
            if value.shape != shape or value.dtype != dtype or value.device != self.device:
                raise ValueError("Probe arrays must have the documented shape, dtype and device")
        wp.launch(_offline_added_mass_step, dim=self.count, device=self.device,
                  inputs=[velocity, times, fractions, releases, wp.float64(dt), self.matrix,
                          self.previous, self.previous_time, self.valid, self.output])
