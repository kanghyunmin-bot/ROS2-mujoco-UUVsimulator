"""Lazy Ping360 sample cache."""

from __future__ import annotations

from .waterline import surface_at

from typing import Any

from .ros2_publish_ping360_cache_state import Ping360PublishCache


def submerged_profile(owner, data, sim_t):
    """Skip dry pings and do not backfill them on re-entry."""
    sonar = owner._ping360
    position = data.site_xpos[sonar.site_id]
    if position[2] >= surface_at(owner, position, sim_t):
        sonar._latest = None
        sonar._next_profile_t = -1.0
        return None
    return sonar.update(data, sim_t)


def get_ping360_sample(cache: Ping360PublishCache, owner, data, state: Any) -> Any | None:
    if owner._ping360 is None or not owner._ping360.active:
        return None
    if cache.sample is None:
        cache.sample = submerged_profile(owner, data, state.sim_t)
    return cache.sample


__all__ = ["get_ping360_sample"]
