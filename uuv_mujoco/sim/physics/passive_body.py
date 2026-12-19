"""Optional instantaneous body resistance for measured-command CPU studies."""

from dataclasses import dataclass, field
from fractions import Fraction
from math import isfinite
from numbers import Real

import numpy as np

from .turn_resistance import TurnResistance


def _scalar(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError("Expected a real scalar")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError("Coefficient out of range") from exc
    if not isfinite(result):
        raise ValueError("Expected a finite coefficient")
    return result


def _positive_semidefinite(matrix):
    """Check the six stored FP64 coefficients per row once, at setup.

    Exact Schur complements distinguish a null direction from a tiny
    negative one. An exactly zero pivot must have a zero residual row.
    """
    rows = [[Fraction.from_float(float(x)) for x in row] for row in matrix]
    for k, row in enumerate(rows):
        pivot = row[k]
        if pivot < 0:
            return False
        if not pivot:
            if any(row[k + 1:]):
                return False
            continue
        for i in range(k + 1, len(rows)):
            ratio = rows[i][k] / pivot
            for b in range(k + 1, len(rows)):
                rows[i][b] -= ratio * row[b]
    return True


@dataclass(frozen=True)
class Exchange:
    """One power-neutral pair in [u, v, w, p, q, r] order.

    Multiply the signed (or absolute) relative speed on the driver axis by
    the scale. For the resulting k, add -k*nu[j] on i and +k*nu[i] on j.
    The scale carries the SI units required by the selected axes.
    """

    i: int
    j: int
    driver: int
    scale: float
    absolute: bool

    def __post_init__(self):
        if (any(type(a) is not int or not 0 <= a < 6 for a in (self.i, self.j, self.driver))
                or self.i == self.j or type(self.absolute) is not bool):
            raise ValueError("Expected distinct body axes and a finite exchange scale")
        object.__setattr__(self, "scale", _scalar(self.scale))


def _frozen_array(value, shape):
    data = np.asarray(value)
    if data.dtype.kind not in "iuf":
        raise ValueError("Expected real numeric coefficients")
    data = np.asarray(data, dtype=float)
    if data.shape != shape or not np.isfinite(data).all():
        raise ValueError(f"Expected finite coefficients of shape {shape}")
    return np.frombuffer(data.tobytes(), dtype=float).reshape(shape)


@dataclass(frozen=True, eq=False)
class PassiveBodyResistance:
    """Wrench at the center of mass for the CPU body transfer hook.

    For the water-relative twist v, dissipate v.T @ linear @ v plus the
    per-axis cubic losses and optional slow-turn drag. Paired exchanges
    redistribute power. All coefficients are supplied by the experiment.
    Leave equivalent diagonal and residual forces disabled in the caller.
    """

    linear: np.ndarray
    quadratic: np.ndarray
    exchanges: tuple[Exchange, ...] = ()
    yaw_boost: float = 0.
    yaw_transition: float = 1.
    _turn: TurnResistance | None = field(init=False, repr=False)

    def __post_init__(self):
        linear = _frozen_array(self.linear, (6, 6))
        quadratic = _frozen_array(self.quadratic, (6,))
        pairs = tuple(self.exchanges)
        if (not np.array_equal(linear, linear.T) or not _positive_semidefinite(linear)
                or np.any(quadratic < 0.)):
            raise ValueError("Expected symmetric positive semidefinite drag and nonnegative squares")
        if not all(isinstance(pair, Exchange) for pair in pairs):
            raise ValueError("Expected validated velocity exchanges")
        boost = _scalar(self.yaw_boost)
        transition = _scalar(self.yaw_transition)
        if transition <= 0.:
            raise ValueError("Expected a positive turn transition")
        turn = None
        if boost != 0.:
            turn = TurnResistance(float(linear[5, 5]), boost, transition, float(quadratic[5]))
        object.__setattr__(self, "linear", linear)
        object.__setattr__(self, "quadratic", quadratic)
        object.__setattr__(self, "exchanges", pairs)
        object.__setattr__(self, "yaw_boost", boost)
        object.__setattr__(self, "yaw_transition", transition)
        object.__setattr__(self, "_turn", turn)

    def wrench(self, nu):
        """Return body forces and moments in N and N m for a single twist."""
        v = np.asarray(nu)
        if v.dtype.kind not in "iuf":
            raise ValueError("Expected real numeric velocities")
        v = np.asarray(v, dtype=float)
        if v.shape != (6,) or not np.isfinite(v).all():
            raise ValueError("Expected six finite relative body velocities")
        with np.errstate(over="ignore", invalid="ignore"):
            force = -(self.linear @ v) - self.quadratic * np.abs(v) * v
            if self._turn is not None:
                r = v[5]
                regular = self._turn.linear + self._turn.quadratic * abs(r)
                force[5] -= (self._turn.coefficient(r) - regular) * r
            for pair in self.exchanges:
                speed = v[pair.driver]
                k = pair.scale * (abs(speed) if pair.absolute else speed)
                force[pair.i] -= k * v[pair.j]
                force[pair.j] += k * v[pair.i]
        if not np.isfinite(force).all():
            raise ValueError("Unrepresentable body wrench")
        return force
