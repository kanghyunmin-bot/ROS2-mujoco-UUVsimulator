"""Clip sealed primitives at a horizontal water plane and sum volume moments."""

from dataclasses import dataclass
from itertools import product
from math import factorial, pi

import numpy as np

from .hydrostatic_fraction_helpers import submerged_fraction_ellipsoid

_NODES, _WEIGHTS = np.polynomial.legendre.leggauss(24)


def _box(size, normal, depth):
    # Map a uniform box onto independent nonnegative projected coordinates.
    # Inclusion-exclusion over the upper bounds integrates each truncated
    # simplex. Its centroid in each projected dimension is h / (n + 1).
    widths = 2 * size * np.abs(normal)
    active = widths > max(widths) * 1.e-9
    w = widths[active].astype(np.longdouble)
    n = len(w)
    height = np.sum(w) / 2 - abs(depth)
    total = np.longdouble(0.)
    first = np.zeros(n, dtype=np.longdouble)
    for bits in product((0, 1), repeat=n):
        shift = w * bits
        h = max(0., height - shift.sum())
        term = (-1)**sum(bits) * h**n
        total += term
        first += term * (shift + h / (n + 1))
    denom = factorial(n) * w.prod()
    small = float(np.clip(total / denom, 0., .5))
    fraction = small if depth <= 0 else 1. - small
    offset = np.zeros(3)
    if fraction > 0:
        # Reflection of the dry cap gives the same wet first moment.
        offset[active] = (first / w - total / 2) * (
            2 * size[active] * np.sign(normal[active])) / (denom * fraction)
    return fraction, offset


def _cylinder(radius, half_length, normal, depth):
    # Integrate circular segments along the local z-axis. Split at the
    # two tangent disks so that the near-vertical limit is well resolved.
    radial = float(np.linalg.norm(normal[:2]))
    axial = abs(normal[2])
    sign = np.sign(normal[2])
    length = half_length
    if radial < 1.e-10:
        cut = np.clip(depth, -length, length)
        return (cut + length) / (2 * length), np.array([0., 0., sign * (cut - length) / 2])
    lo, hi = -length, length
    if axial > 1.e-10:
        lo, hi = np.clip((depth + radius * radial * np.array([-1., 1.])) / axial, -length, length)
    weights = _WEIGHTS * ((hi - lo) / 2)
    z = (hi + lo) / 2 + (hi - lo) / 2 * _NODES
    cut = np.clip((depth - axial * z) / radial, -radius, radius)
    chord = np.sqrt(np.maximum(0., (radius + cut) * (radius - cut)))
    area = radius**2 * np.arccos(-cut / radius) + cut * chord
    # The two terms above cancel near the bottom tangent. Integrating the
    # circular chord gives this convergent small-cap expansion instead.
    height = radius + cut
    ratio = height / radius
    thin = height < radius * 1.e-4
    area[thin] = (4 / 3 * np.sqrt(2 * radius) * height[thin] * np.sqrt(height[thin])
                  * (1 - 3 / 20 * ratio[thin] - 3 / 224 * ratio[thin]**2))
    full = pi * radius**2 * (lo + length)
    volume = full + weights @ area
    if volume <= 0:
        return 0., np.zeros(3)
    moment = np.empty(3)
    moment[:2] = normal[:2] / radial * (weights @ (-2 / 3 * chord**3))
    moment[2] = sign * (full * (lo - length) / 2 + weights @ (z * area))
    return min(1., volume / (2 * length * pi * radius**2)), moment / volume


@dataclass(frozen=True)
class Solid:
    """Sealed primitive in body coordinates. Sizes follow MJCF half-extents."""

    shape: str
    center: np.ndarray
    rotation: np.ndarray
    size: np.ndarray

    def __post_init__(self):
        count = {"box": 3, "cylinder": 2, "sphere": 1}.get(self.shape)
        if (count is None or self.size.shape != (count,) or self.center.shape != (3,)
                or self.rotation.shape != (3, 3) or not np.isfinite(self.size).all()
                or not np.isfinite(self.center).all() or not np.all(self.size > 0.)
                or not np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-8)
                or not np.isclose(np.linalg.det(self.rotation), 1.)):
            raise ValueError("invalid displacement primitive")

    @property
    def volume(self):
        """Return full geometric volume in cubic meters."""
        if self.shape == "box":
            return float(8 * self.size.prod())
        if self.shape == "sphere":
            return 4 / 3 * pi * self.size[0]**3
        return 2 * pi * self.size[0]**2 * self.size[1]

    def wet(self, up_body, surface_above_origin):
        """Return submerged volume and its centroid in body coordinates."""
        normal = self.rotation.T @ up_body
        depth = surface_above_origin - up_body @ self.center
        r = self.size[0]
        if self.shape == "box":
            extent = np.abs(normal) @ self.size
        elif self.shape == "sphere":
            extent = r
        else:
            extent = r * np.linalg.norm(normal[:2]) + self.size[1] * abs(normal[2])
        if depth >= extent:
            return self.volume, self.center
        if depth <= -extent:
            return 0., self.center
        if self.shape == "box":
            fraction, offset = _box(self.size, normal, depth)
        elif self.shape == "sphere":
            fraction = submerged_fraction_ellipsoid(depth, r)
            offset = -normal * (3 * (r - depth)**2 / (4 * (2 * r - depth)))
        else:
            fraction, offset = _cylinder(r, self.size[1], normal, depth)
        return fraction * self.volume, self.center + self.rotation @ offset


class DisplacementHull:
    """Sum non-overlapping sealed volumes. Open voids have no displacement."""

    def __init__(self, solids):
        self.solids = tuple(solids)
        if not self.solids:
            raise ValueError("at least one displacement primitive is required")
        self.volume = sum(p.volume for p in self.solids)
        self.center = sum(p.volume * p.center for p in self.solids) / self.volume
        self.radius = max(np.linalg.norm(p.center) + np.linalg.norm(p.size) for p in self.solids)

    def submerged(self, origin, rotation, surface_z):
        """Return volume fraction and world centroid for one local plane."""
        depth = surface_z - origin[2]
        if abs(depth) >= self.radius:
            return float(depth > 0.), origin + rotation @ self.center
        volume = 0.
        moment = np.zeros(3)
        for part in self.solids:
            v, center = part.wet(rotation[2], depth)
            volume += v
            moment += v * center
        center = moment / volume if volume > 0. else self.center
        return float(volume / self.volume), origin + rotation @ center
