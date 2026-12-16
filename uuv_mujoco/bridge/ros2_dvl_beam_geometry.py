"""MuJoCo ray geometry for the four Water Linked A50 bottom-track beams."""

from __future__ import annotations

from .waterline import surface_at

from typing import Any, NamedTuple

import mujoco
import numpy as np


BeamRanges = tuple[float | None, float | None, float | None, float | None]
BeamIncidences = tuple[float, float, float, float]
# MuJoCo group 5 is reserved by the active scenes for transparent water and
# other rendering-only geometry.  A DVL ray must see physical terrain and
# obstacles, not the boundary of the visual water volume.
DVL_RAY_GEOM_GROUPS = np.asarray((1, 1, 1, 1, 1, 0), dtype=np.uint8)


class _BeamQuery(NamedTuple):
    model: mujoco.MjModel
    scene: mujoco.MjData
    origin: np.ndarray
    rotation: np.ndarray
    exclude: int
    directions: tuple


def dvl_beam_geometry_from_mujoco(
    bridge: Any,
    data: mujoco.MjData,
) -> tuple[BeamRanges | None, BeamIncidences | None]:
    """Raycast all A50 beams and return range [m] and incidence cosine."""

    sensor_model = getattr(bridge, "_dvl_sensor_model", None)
    site_id = int(getattr(bridge, "_dvl_site_id", -1))
    if sensor_model is None or site_id < 0:
        return None, None

    return cast_beams(prepare_beams(bridge, data))


def prepare_beams(bridge, data):
    """Resolve mount trim and the current surface without passing the bridge to a worker."""
    site_id = bridge._dvl_site_id
    origin_world = np.asarray(data.site_xpos[site_id], dtype=np.float64).copy()
    if origin_world[2] >= surface_at(bridge, origin_world, data.time):
        return None
    rotation_world_dvl = np.asarray(
        data.site_xmat[site_id],
        dtype=np.float64,
    ).reshape(3, 3)
    if getattr(bridge, "sensor_input", None) is not None:
        # Beam directions and measured velocity must use the same mount trim.
        world_body = data.xmat[bridge._base_id].reshape(3, 3)
        rotation_world_dvl = world_body @ (bridge._dvl_body_frd_to_dvl_frd @ bridge._bmj_to_frd).T
    body_exclude = int(getattr(bridge, "_base_id", -1))
    return _BeamQuery(bridge.model, data, origin_world, rotation_world_dvl, body_exclude,
                      bridge._dvl_sensor_model.directions_frd)


def cast_beams(query: _BeamQuery | None) -> tuple[BeamRanges, BeamIncidences]:
    """Compute all four returns without advancing the sensor model or its RNG."""
    if query is None:
        return (None, None, None, None), (0., 0., 0., 0.)
    model, data, origin_world, rotation_world_dvl, body_exclude, directions = query
    # All four beams share the same capture pose and exclusion mask.
    rays = np.asarray(directions, dtype=float) @ rotation_world_dvl.T
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    n = len(rays)
    ids = np.empty(n, dtype=np.int32)
    distances = np.empty(n)
    normals = np.zeros_like(rays)
    mujoco.mj_multiRay(model, data, origin_world, rays.ravel(), DVL_RAY_GEOM_GROUPS,
                       True, body_exclude, ids, distances, normals.ravel(), n, np.inf)
    lengths = np.linalg.norm(normals, axis=1)
    valid = (ids >= 0) & (distances >= 0.) & np.isfinite(distances)
    projected = np.abs(np.einsum("ij,ij->i", rays, normals))
    incidence = np.divide(projected, lengths, out=np.zeros(n), where=valid & (lengths > 1e-12))
    return (tuple(float(x) if ok else None for x, ok in zip(distances, valid)),
            tuple(np.minimum(incidence, 1.).tolist()))


def dvl_beam_geometry_if_capture_due(
    bridge: Any,
    data: mujoco.MjData,
    sim_t: float,
) -> tuple[BeamRanges | None, BeamIncidences | None]:
    """Avoid raycasts on bridge updates where no A50 capture is scheduled."""

    if dvl_capture_due(bridge, sim_t):
        return dvl_beam_geometry_from_mujoco(bridge, data)
    return None, None


def dvl_capture_due(bridge: Any, sim_t: float) -> bool:
    """Share the same initial, rewind and periodic gates across sensor adapters."""
    timing = getattr(bridge, "_dvl_sensor_timing", None)
    if timing is None:
        return False
    epsilon_s = timing.config.schedule.epsilon_s
    last_advance_time_s = getattr(
        bridge,
        "_dvl_sensor_last_advance_time_s",
        None,
    )
    rewound = (
        last_advance_time_s is not None
        and sim_t + epsilon_s < float(last_advance_time_s)
    )
    needs_anchor = bool(getattr(bridge, "_dvl_sensor_needs_time_anchor", False))
    return rewound or needs_anchor or sim_t + epsilon_s >= timing.next_capture_time_s


__all__ = [
    "BeamIncidences",
    "BeamRanges",
    "DVL_RAY_GEOM_GROUPS",
    "dvl_capture_due",
    "dvl_beam_geometry_from_mujoco",
    "dvl_beam_geometry_if_capture_due",
]
