"""Optional horizontal water relaxation for sampled, submerged free motion."""

import math

import numpy as np


class PlanarFluidMemory:
    """Carry a local water velocity between steps in world coordinates.

    An initially co-moving parcel exchanges horizontal impulse with the hull.
    With P the orthonormal body XY basis, slip s = v - P.T @ water and
    alpha = 1 - exp(-dt * submerged / tau), the parcel receives M alpha P s.
    The body receives its opposite. Combined work plus stored energy change
    is -M alpha (1 - alpha/2) |s|^2, before passive drag. The energy of the
    initial parcel is a release assumption, not a measured physical load.
    """

    def __init__(self, mass_kg: float, tau_s: float, transition_m_s: float):
        values = mass_kg, tau_s, transition_m_s
        if not all(math.isfinite(x) and x > 0 for x in values):
            raise ValueError("Expected positive finite water parameters")
        self.mass, self.tau, self.transition = values
        self.reset()

    def reset(self):
        self.water = np.zeros(3)
        self.last = None

    @property
    def energy(self):
        return .5 * self.mass * float(self.water @ self.water)

    def force(self, time, dt, axes, velocity, damping, submerged):
        """Replace only the linear XY drag. Damping already includes immersion."""
        v = np.asarray(velocity, dtype=float)
        if not (math.isfinite(time) and math.isfinite(dt) and dt > 0
                and 0 <= submerged <= 1 and v.shape == (2,)
                and np.isfinite(v).all() and np.isfinite(damping).all()
                and np.min(damping) >= 0 and np.isfinite(axes).all()):
            raise ValueError("Invalid fluid step")
        if not submerged:
            self.reset()
            return np.zeros(2)
        if self.last is not None and time <= self.last:
            raise ValueError("Reset water memory before restarting the clock")
        if self.last is None or abs(time - self.last - dt) > 1.e-7:
            self.water = axes @ v
        self.last = time
        slip = v - axes.T @ self.water
        alpha = -math.expm1(-dt * submerged / self.tau)
        self.water += alpha * (axes @ slip)
        fraction = .1 + .9 * min(1., math.hypot(*v) / self.transition)
        return -fraction * np.asarray(damping) * v - (self.mass * alpha / dt) * slip
