"""Ping360 beam-hit extraction from MuJoCo raycasts."""

from __future__ import annotations

from collections.abc import Iterator
from functools import lru_cache

import mujoco
import numpy as np

from .ping360_beam_model import angle_grad_to_rad, beam_directions_local
from .ping360_types import Ping360Config, Ping360EffectiveSettings


def iter_beam_returns(
    *,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_id: int,
    base_body_id: int,
    geomgroup: np.ndarray,
    config: Ping360Config,
    settings: Ping360EffectiveSettings,
    angle_grad: int,
) -> Iterator[tuple[float, int, float]]:
    if site_id < 0:
        return

    origin = data.site_xpos[site_id]
    site_rot = data.site_xmat[site_id].reshape(3, 3)
    directions, weights = _beam_fan(angle_grad, config.horizontal_ray_count, config.vertical_ray_count,
                                    config.horizontal_beamwidth_deg, config.vertical_beamwidth_deg)
    rays = directions @ site_rot.T
    lengths = np.linalg.norm(rays, axis=1)
    if np.any(lengths <= 1.e-12):
        return
    rays /= lengths[:, None]
    ids = np.empty(len(rays), np.int32)
    distances = np.empty(len(rays))
    # Each beam shares one capture pose and one acoustic geometry mask.
    mujoco.mj_multiRay(model, data, origin, rays.ravel(), geomgroup, True, base_body_id,
                       ids, distances, None, len(rays), settings.effective_range_m)
    for dist, geom_id, weight in zip(distances, ids, weights):
        if geom_id >= 0 and config.min_range_m <= dist <= settings.effective_range_m:
            yield float(dist), int(geom_id), weight


@lru_cache(maxsize=512)
def _beam_fan(angle_grad, h_count, v_count, h_width, v_width):
    # Cache a full sweep. Changes to beam geometry select a new entry.
    config = Ping360Config(horizontal_ray_count=h_count, vertical_ray_count=v_count,
                           horizontal_beamwidth_deg=h_width, vertical_beamwidth_deg=v_width)
    samples = beam_directions_local(config, angle_grad_to_rad(angle_grad))
    directions, weights = zip(*samples)
    local = np.array(directions)
    local.setflags(write=False)
    return local, weights


__all__ = ["iter_beam_returns"]
