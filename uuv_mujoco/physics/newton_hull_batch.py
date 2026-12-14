"""Device-side adapter for one distributed load per Newton world.

The velocity stored by Newton belongs to the COM, while the sampled fluid
model takes body-origin velocity. Wrenches return in world axes about the COM.
The caller clears body forces once per step before including external loads.
"""

import numpy as np
import warp as wp

from .warp_hydrodynamics import WarpHydrodynamicsBatch


@wp.kernel
def _read_state(
    ids: wp.array(dtype=int),
    pose: wp.array(dtype=wp.transform),
    twist: wp.array(dtype=wp.spatial_vector),
    com: wp.array(dtype=wp.vec3d),
    positions: wp.array(dtype=wp.vec3d),
    rotations: wp.array(dtype=wp.mat33d),
    velocities: wp.array(dtype=wp.vec3d),
    angular: wp.array(dtype=wp.vec3d),
):
    i = wp.tid()
    h = ids[i]
    r = wp.quat_to_matrix(wp.quatd(wp.transform_get_rotation(pose[h])))
    w = wp.vec3d(wp.spatial_bottom(twist[h]))
    positions[i] = wp.vec3d(wp.transform_get_translation(pose[h]))
    rotations[i] = r
    angular[i] = w
    velocities[i] = wp.vec3d(wp.spatial_top(twist[h])) - wp.cross(w, r * com[i])


@wp.kernel
def _apply_load(
    ids: wp.array(dtype=int),
    forces: wp.array(dtype=wp.vec3d),
    torques: wp.array(dtype=wp.vec3d),
    body_f: wp.array(dtype=wp.spatial_vector),
):
    i = wp.tid()
    h = ids[i]
    body_f[h] += wp.spatial_vector(wp.vec3(forces[i]), wp.vec3(torques[i]))


class NewtonHullBatch:
    """Precompute body indexing. All per-step operations stay on one device."""

    def __init__(self, config, model, hulls):
        ids = np.asarray(hulls)
        if (ids.shape != (model.world_count,) or ids.dtype.kind not in "iu"
                or not len(ids) or np.any(ids < 0) or np.any(ids >= model.body_count)
                or not np.array_equal(model.body_world.numpy()[ids], np.arange(len(ids)))):
            raise ValueError("expected one distinct hull body in world order")
        self.ids = wp.array(ids, dtype=int, device=model.device)
        self.batch = WarpHydrodynamicsBatch(config, len(ids), model.device)
        self.batch.assign(references=model.body_com.numpy()[ids])

    def apply(self, state):
        b = self.batch
        wp.launch(_read_state, b.batch_size, device=b.device,
                  inputs=[self.ids, state.body_q, state.body_qd, b.references,
                          b.positions, b.rotations, b.velocities, b.angular])
        b.launch()
        wp.launch(_apply_load, b.batch_size, device=b.device,
                  inputs=[self.ids, b.forces, b.torques, state.body_f])
