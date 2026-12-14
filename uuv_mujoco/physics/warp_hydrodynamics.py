"""Opt-in batched Warp port of the existing distributed hull equations.

All vectors use world axes except static geometry and damping coefficients.
Input linear velocity is at the body origin; output wrench is about the
configured body-fixed reference. Environment inputs are sampled at each patch
by the caller. No field solver, state integration, or runtime selection occurs.
The same float64 kernels run on CPU and CUDA. A batch shares one validated
vehicle config; create another batch for a different vehicle geometry.
"""

import numpy as np
import warp as wp


@wp.func
def _limit(v: wp.vec3d, limit: wp.float64):
    length = wp.length(v)
    return v * wp.min(wp.float64(1.0), limit / wp.max(length, wp.float64(1e-30)))


@wp.kernel
def _patches(
    positions: wp.array(dtype=wp.vec3d), rotations: wp.array(dtype=wp.mat33d),
    velocities: wp.array(dtype=wp.vec3d), angular: wp.array(dtype=wp.vec3d),
    references: wp.array(dtype=wp.vec3d), currents: wp.array2d(dtype=wp.vec3d),
    surfaces: wp.array2d(dtype=wp.float64),
    offsets: wp.array(dtype=wp.vec3d), normals: wp.array(dtype=wp.vec3d),
    areas: wp.array(dtype=wp.float64), volumes: wp.array(dtype=wp.float64),
    heights: wp.array(dtype=wp.float64), normal_coeff: wp.array(dtype=wp.float64),
    skin_coeff: wp.array(dtype=wp.float64), axes: wp.array(dtype=wp.vec3d),
    density: wp.float64, gravity: wp.float64, buoyancy_scale: wp.float64,
    speed_limit: wp.float64, force_limit: wp.float64,
    fractions: wp.array2d(dtype=wp.float64),
    dynamic: wp.array2d(dtype=wp.vec3d), dynamic_torque: wp.array2d(dtype=wp.vec3d),
    buoyancy: wp.array2d(dtype=wp.vec3d), buoyancy_torque: wp.array2d(dtype=wp.vec3d),
):
    b, j = wp.tid()
    r = rotations[b]
    offset = r * offsets[j]
    point = positions[b] + offset
    lever = offset - r * references[b]
    normal = r * normals[j]
    relative = _limit(velocities[b] + wp.cross(angular[b], offset) - currents[b, j], speed_limit)
    fraction = wp.clamp((surfaces[b, j] - point[2] + heights[j]) / (wp.float64(2.0) * heights[j]), wp.float64(0.0), wp.float64(1.0))
    buoyancy_lever = lever
    if axes[j][0] > wp.float64(0.0):
        vertical = wp.transpose(r) * wp.vec3d(0.0, 0.0, 1.0)
        squared = wp.cw_mul(axes[j], axes[j])
        direction = wp.cw_mul(squared, vertical)
        radius = wp.sqrt(wp.dot(direction, vertical))
        cut = wp.clamp((surfaces[b, j] - point[2]) / radius, wp.float64(-1.0), wp.float64(1.0))
        fraction = (wp.float64(1.0) + cut) * (wp.float64(1.0) + cut) * (wp.float64(2.0) - cut) / wp.float64(4.0)
        centroid = -wp.float64(0.75) * (wp.float64(1.0) - cut) * (wp.float64(1.0) - cut) / (wp.float64(2.0) - cut)
        buoyancy_lever = lever + r * direction * (centroid / radius)
    speed = wp.dot(relative, normal)
    form = -wp.float64(0.5) * density * normal_coeff[j] * areas[j] * fraction * wp.abs(speed) * speed * normal
    tangent = relative - speed * normal
    skin = -wp.float64(0.5) * density * skin_coeff[j] * areas[j] * fraction * wp.length(tangent) * tangent
    largest = wp.max(wp.length(form), wp.max(wp.length(skin), wp.length(form + skin)))
    scale = wp.min(wp.float64(1.0), force_limit / wp.max(largest, wp.float64(1e-30)))
    drag = (form + skin) * scale
    lift = wp.vec3d(0.0, 0.0, density * gravity * volumes[j] * fraction * buoyancy_scale)
    fractions[b, j] = fraction
    dynamic[b, j] = drag
    dynamic_torque[b, j] = wp.cross(lever, drag)
    buoyancy[b, j] = lift
    buoyancy_torque[b, j] = wp.cross(buoyancy_lever, lift)


@wp.kernel
def _reduce(
    rotations: wp.array(dtype=wp.mat33d), velocities: wp.array(dtype=wp.vec3d),
    angular: wp.array(dtype=wp.vec3d), references: wp.array(dtype=wp.vec3d),
    reference_current: wp.array(dtype=wp.vec3d), volumes: wp.array(dtype=wp.float64),
    linear: wp.array(dtype=wp.float64), quadratic: wp.array(dtype=wp.float64),
    restoring: wp.vec3d, force_limit: wp.float64, torque_limit: wp.float64,
    fractions: wp.array2d(dtype=wp.float64), dynamic: wp.array2d(dtype=wp.vec3d),
    dynamic_torque: wp.array2d(dtype=wp.vec3d), buoyancy: wp.array2d(dtype=wp.vec3d),
    buoyancy_torque: wp.array2d(dtype=wp.vec3d), count: int,
    forces: wp.array(dtype=wp.vec3d), torques: wp.array(dtype=wp.vec3d),
    safety: wp.array(dtype=wp.float64),
):
    b = wp.tid()
    drag = wp.vec3d()
    drag_torque = wp.vec3d()
    lift = wp.vec3d()
    lift_torque = wp.vec3d()
    volume = wp.float64(0.0)
    immersed = wp.float64(0.0)
    for j in range(count):
        drag += dynamic[b, j]
        drag_torque += dynamic_torque[b, j]
        lift += buoyancy[b, j]
        lift_torque += buoyancy_torque[b, j]
        volume += volumes[j]
        immersed += volumes[j] * fractions[b, j]
    r = rotations[b]
    velocity = wp.transpose(r) * (velocities[b] + wp.cross(angular[b], r * references[b]) - reference_current[b])
    spin = wp.transpose(r) * angular[b]
    residual = wp.vec3d()
    residual_torque = wp.vec3d()
    immersion = wp.float64(0.0)
    if volume > wp.float64(0.0):
        immersion = immersed / volume
    for i in range(3):
        residual[i] = -immersion * (linear[i] + quadratic[i] * wp.abs(velocity[i])) * velocity[i]
        residual_torque[i] = -immersion * (linear[i + 3] + quadratic[i + 3] * wp.abs(spin[i])) * spin[i]
    drag += r * residual
    drag_torque += r * residual_torque
    scale = wp.min(wp.float64(1.0), wp.min(force_limit / wp.max(wp.length(drag), wp.float64(1e-30)), torque_limit / wp.max(wp.length(drag_torque), wp.float64(1e-30))))
    roll = wp.atan2(r[2, 1], r[2, 2])
    pitch = wp.atan2(-r[2, 0], wp.sqrt(r[0, 0] * r[0, 0] + r[1, 0] * r[1, 0]))
    restore = -wp.cw_mul(restoring, wp.vec3d(roll, pitch, 0.0))
    forces[b] = lift + scale * drag
    torques[b] = lift_torque + scale * drag_torque + r * restore
    safety[b] = scale


class WarpHydrodynamicsBatch:
    """Preallocated buffers and kernels using DistributedHydrodynamicsConfig.

    Upload only changing state/environment using ``assign``. ``launch`` performs
    no host copies or Warp allocations; outputs stay on the selected device.
    Float64 is deliberate for numerical verification and is not a claim of
    optimal GPU throughput. The reference NumPy implementation remains intact.
    """

    def __init__(self, config, batch_size=1, device="cpu"):
        if not config.active or config.patch_count < 1:
            raise ValueError("an active distributed hydrodynamics config is required")
        if isinstance(batch_size, bool) or int(batch_size) != batch_size or batch_size < 1:
            raise ValueError("batch_size must be a positive integer")
        self.config, self.batch_size, self.device = config, int(batch_size), wp.get_device(device)
        self.patch_count = config.patch_count
        self.static = {}
        vectors = {"positions_body_m", "normals_body", "buoyancy_ellipsoid_half_axes_m"}
        for name in ("positions_body_m", "normals_body", "areas_m2", "volume_shares_m3", "half_heights_m", "normal_drag_coefficients", "skin_drag_coefficients", "buoyancy_ellipsoid_half_axes_m", "residual_linear_damping", "residual_quadratic_damping"):
            value = getattr(config, name)
            if value is None:
                value = np.zeros((self.patch_count, 3))
            self.static[name] = wp.array(value, dtype=wp.vec3d if name in vectors else wp.float64, device=self.device)
        for name in ("positions", "velocities", "angular", "references", "reference_current", "forces", "torques"):
            setattr(self, name, wp.zeros(self.batch_size, dtype=wp.vec3d, device=self.device))
        self.rotations = wp.array(np.broadcast_to(np.eye(3), (self.batch_size, 3, 3)).copy(), dtype=wp.mat33d, device=self.device)
        shape = (self.batch_size, self.patch_count)
        for name in ("currents", "dynamic", "dynamic_torque", "buoyancy", "buoyancy_torque"):
            setattr(self, name, wp.zeros(shape, dtype=wp.vec3d, device=self.device))
        self.surfaces = wp.zeros(shape, dtype=wp.float64, device=self.device)
        self.fractions = wp.zeros(shape, dtype=wp.float64, device=self.device)
        self.safety = wp.zeros(self.batch_size, dtype=wp.float64, device=self.device)

    def assign(self, **values):
        """Validate and upload selected changing inputs; missing inputs persist."""
        shapes = {"positions": (self.batch_size, 3), "rotations": (self.batch_size, 3, 3), "velocities": (self.batch_size, 3), "angular": (self.batch_size, 3), "references": (self.batch_size, 3), "reference_current": (self.batch_size, 3), "currents": (self.batch_size, self.patch_count, 3), "surfaces": (self.batch_size, self.patch_count)}
        checked = {}
        for name, value in values.items():
            if name not in shapes:
                raise ValueError(f"unknown input {name}")
            array = np.asarray(value, dtype=np.float64)
            if array.shape != shapes[name] or not np.all(np.isfinite(array)):
                raise ValueError(f"{name} must be finite with shape {shapes[name]}")
            if name == "rotations" and (not np.allclose(array.transpose(0, 2, 1) @ array, np.eye(3), atol=1e-7, rtol=0) or not np.allclose(np.linalg.det(array), 1, atol=1e-7, rtol=0)):
                raise ValueError("rotations must be proper orthonormal matrices")
            checked[name] = np.ascontiguousarray(array)
        for name, array in checked.items():
            getattr(self, name).assign(array)

    def launch(self):
        """Overwrite all output buffers; no force accumulation across calls."""
        c, s = self.config, self.static
        wp.launch(_patches, (self.batch_size, self.patch_count), inputs=[self.positions, self.rotations, self.velocities, self.angular, self.references, self.currents, self.surfaces, s["positions_body_m"], s["normals_body"], s["areas_m2"], s["volume_shares_m3"], s["half_heights_m"], s["normal_drag_coefficients"], s["skin_drag_coefficients"], s["buoyancy_ellipsoid_half_axes_m"], c.fluid_density_kg_m3, c.gravity_mps2, c.buoyancy_scale, c.max_relative_speed_mps, c.max_patch_force_n, self.fractions, self.dynamic, self.dynamic_torque, self.buoyancy, self.buoyancy_torque], device=self.device)
        wp.launch(_reduce, self.batch_size, inputs=[self.rotations, self.velocities, self.angular, self.references, self.reference_current, s["volume_shares_m3"], s["residual_linear_damping"], s["residual_quadratic_damping"], wp.vec3d(*c.residual_restoring_stiffness_nm_per_rad), c.max_total_force_n, c.max_total_torque_nm, self.fractions, self.dynamic, self.dynamic_torque, self.buoyancy, self.buoyancy_torque, self.patch_count, self.forces, self.torques, self.safety], device=self.device)
