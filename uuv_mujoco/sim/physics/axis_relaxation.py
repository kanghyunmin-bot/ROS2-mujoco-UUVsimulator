"""Optional scalar fluid response for offline, still-water sensitivity tests."""

from math import expm1, isfinite


class AxisRelaxation:
    """Exchange momentum with one co-moving linear or angular fluid state.

    For held rate v, the exchange impulse is -M alpha (v - u), with
    alpha in [0, 1]. Work on the hull plus stored energy change equals
    -M alpha (1 - alpha/2) (v - u)^2. This is a scalar memory model,
    not an identified added-mass tensor. The initial stored energy is
    a release assumption. Use one instance per local axis per vehicle.
    """

    def __init__(self, inertia: float, seconds: float):
        if not all(isfinite(x) and x > 0 for x in (inertia, seconds)):
            raise ValueError("Expected positive finite inertia and time constant")
        self.inertia = inertia
        self.seconds = seconds
        self.reset()

    def reset(self):
        self._rate = 0.
        self._next = None

    @property
    def energy(self) -> float:
        return .5 * self.inertia * self._rate**2

    def step(self, time: float, dt: float, rate: float, wet: float) -> float:
        """Return mean force or torque for one contiguous integration step."""
        if (not all(map(isfinite, (time, dt, rate, wet))) or dt <= 0 or not 0 <= wet <= 1
                or (self._next is not None and abs(time - self._next) > 1.e-8)):
            raise ValueError("Invalid fluid state or clock discontinuity")
        if wet == 0:
            self.reset()
            return 0.
        old = rate if self._next is None else self._rate
        delta = -expm1(-dt * wet / self.seconds) * (rate - old)
        load = -self.inertia * delta / dt
        if not isfinite(load) or not isfinite(time + dt):
            raise ValueError("Non-finite load or time")
        self._rate = old + delta
        self._next = time + dt
        return load


def heave_resistance_delta(speed: float, linear: float, wet: float) -> float:
    """Replace half of the linear heave term with quadratic drag matched at 0.2 m/s.

    Add only to the corresponding still-water linear term -wet * linear * speed.
    The sum dissipates energy at all velocities.
    """
    if not all(map(isfinite, (speed, linear, wet))) or linear < 0 or not 0 <= wet <= 1:
        raise ValueError("Invalid heave load inputs")
    return .5 * wet * linear * speed * (1. - abs(speed) / .2)
