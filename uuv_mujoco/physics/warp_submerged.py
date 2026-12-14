"""Reusable Newton COM load kernel; world twist is linear then angular."""

import warp as wp


@wp.kernel
def submerged_load(
    poses: wp.array(dtype=wp.transform),
    twists: wp.array(dtype=wp.spatial_vector),
    forces: wp.array(dtype=wp.spatial_vector),
    coeff: wp.array(dtype=float),
    current: wp.vec3,
    hull: int,
    lift: float,
    lever: wp.vec3,
):
    # Newton stores the COM twist in world axes, linear components first.
    rot = wp.transform_get_rotation(poses[hull])
    v = wp.quat_rotate_inv(rot, wp.spatial_top(twists[hull]) - current)
    w = wp.quat_rotate_inv(rot, wp.spatial_bottom(twists[hull]))
    drag = wp.vec3()
    moment = wp.vec3()
    for i in range(3):
        drag[i] = -(coeff[i] + coeff[6 + i] * wp.abs(v[i])) * v[i]
        moment[i] = -(coeff[3 + i] + coeff[9 + i] * wp.abs(w[i])) * w[i]
    buoyancy = wp.vec3(0.0, 0.0, lift)
    f = wp.quat_rotate(rot, drag) + buoyancy
    t = wp.quat_rotate(rot, moment) + wp.cross(wp.quat_rotate(rot, lever), buoyancy)
    forces[hull] = forces[hull] + wp.spatial_vector(f, t)
