"""Waterline submerged-fraction helper models."""

from __future__ import annotations

def _clamp_fraction(x: float) -> float:
    # Scalar comparisons also preserve NaN for the simulation failure guard.
    return 0. if x < 0. else 1. if x > 1. else x


def submerged_fraction_linear(depth: float, half_height: float) -> float:
    """Return linear immersed fraction for a box-like hydrostatic proxy."""

    half_height = max(float(half_height), 1e-6)
    return _clamp_fraction((float(depth) + half_height) / (2.0 * half_height))


def submerged_fraction_ellipsoid(depth: float, half_height: float) -> float:
    """Return immersed fraction for an ellipsoid cut by a horizontal water plane."""

    half_height = max(float(half_height), 1e-6)
    normalized_depth = float(depth) / half_height
    if normalized_depth >= 1.:
        return 1.
    if normalized_depth <= -1.:
        return 0.
    frac = 0.5 + 0.75 * normalized_depth - 0.25 * (normalized_depth ** 3)
    return _clamp_fraction(frac)


def submerged_fraction(depth: float, half_height: float, model: str = "ellipsoid") -> float:
    """Return immersed fraction using the selected hydrostatic proxy model."""

    name = str(model).strip().lower()
    if name == "linear":
        return submerged_fraction_linear(depth, half_height)
    return submerged_fraction_ellipsoid(depth, half_height)


__all__ = ["submerged_fraction", "submerged_fraction_ellipsoid", "submerged_fraction_linear"]
