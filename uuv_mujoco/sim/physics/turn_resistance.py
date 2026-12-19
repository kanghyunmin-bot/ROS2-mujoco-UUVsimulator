"""Optional monotone yaw resistance for recorded six-motor simulations."""

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class TurnResistance:
    """Return a damping coefficient in N m s/rad for a relative yaw rate.

    The negative derivative of the rational drag term with respect to the
    rate has magnitude at most boost / 8. The bound below keeps the total
    resisting moment monotone. This law is empirical and has no static bias.
    """
    linear: float
    boost: float
    transition: float
    quadratic: float

    def __post_init__(self):
        if (not all(map(isfinite, (self.linear, self.boost, self.transition, self.quadratic)))
                or self.linear <= 0 or self.transition <= 0 or self.quadratic < 0
                or self.boost < 0 or self.boost > 8. * self.linear):
            raise ValueError("Invalid turn resistance")

    def coefficient(self, rate: float) -> float:
        x = abs(float(rate))
        ratio = x / self.transition
        value = self.linear + self.boost / (1. + ratio * ratio) + self.quadratic * x
        if not isfinite(value) or not isfinite(x):
            raise ValueError("Invalid angular velocity or resistance")
        return value
