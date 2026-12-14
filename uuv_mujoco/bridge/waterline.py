"""Air-water boundary for mounted sensor observations, in world meters."""

import math


def surface_at(owner, position, sim_t):
    sampler = getattr(owner, "_surface_height_sampler", None)
    if sampler is None:
        # Standalone ray tests may have no water boundary.
        return getattr(owner, "_water_surface_z", math.inf)
    height = float(sampler(position, sim_t))
    if not math.isfinite(height):
        raise ValueError("sensor surface height must be finite")
    return height
