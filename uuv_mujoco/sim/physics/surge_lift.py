"""Optional reciprocal surge and heave coupling for offline sensitivity tests."""

from math import isfinite


def surge_lift(surge: float, heave: float, gain: float, wet: float) -> tuple[float, float]:
    """Return body X and Z force in N at COM, for relative speeds in m/s.

    The gain has units kg/m. A positive gain deflects forward motion downward.
    The skew coupling transfers work between axes without adding kinetic energy.
    """
    if not all(map(isfinite, (surge, heave, gain, wet))) or not 0 <= wet <= 1:
        raise ValueError("Invalid flow, gain or immersion")
    factor = gain * wet * abs(surge)
    x, z = factor * heave, -factor * surge
    if not isfinite(x) or not isfinite(z):
        raise ValueError("Non-finite force")
    return x, z
