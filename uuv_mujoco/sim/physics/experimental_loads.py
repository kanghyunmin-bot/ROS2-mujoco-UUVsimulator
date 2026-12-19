"""Opt-in body coupling, disk inflow and a straight unilateral tether.

The parameters are for controlled sensitivity studies. No measured loads or
future poses are needed. Positions are relative to the mass centre unless
explicitly identified as world coordinates. Units are SI.
"""

from dataclasses import dataclass
import math

import numpy as np

from .passive_body import PassiveBodyResistance


def transfer_wrench(nu, coefficients):
    """Evaluate optional passive body drag or the original two neutral pairs."""
    if isinstance(coefficients, PassiveBodyResistance):
        return coefficients.wrench(nu)
    u, v, w, _, q, r = nu
    yaw, pitch = coefficients
    if not math.isfinite(yaw) or not math.isfinite(pitch):
        raise ValueError("Invalid coupling")
    a, b = u * yaw, u * pitch
    return np.array([0., -a * r, -b * q, 0., b * w, a * v])


@dataclass(frozen=True)
class AxialDisk:
    """Bound axial-speed effects using the current rotor's static thrust.

    The actuator integrates shaft speed before this correction. The reference
    speed is the ideal static disk induced speed, with a floor near neutral.
    This is an empirical correction, not a propeller performance map.
    """
    diameter: float
    density: float
    gain: float

    def __post_init__(self):
        if not (all(math.isfinite(x) for x in (self.diameter, self.density, self.gain))
                and self.diameter > 0 and self.density > 0 and self.gain >= 0):
            raise ValueError("Invalid disk parameters")

    def multiplier(self, static_thrust, axial_speed):
        if not (math.isfinite(static_thrust) and math.isfinite(axial_speed)):
            raise ValueError("Invalid disk load or velocity")
        if abs(static_thrust) < 1.e-12:
            return 1.
        area = math.pi * self.diameter**2 / 4.
        induced = math.sqrt(abs(static_thrust) / (2. * self.density * area))
        advance = axial_speed * math.copysign(1., static_thrust) / max(.15, induced)
        return min(1.20, max(.45, 1. - self.gain * advance))


@dataclass(frozen=True)
class TensionLine:
    """Spring and radial dashpot between a fixed eye and a moving body pad."""
    eye_world: tuple
    mount_body: tuple
    rest_length: float
    stiffness: float
    damping: float
    force_limit: float

    def __post_init__(self):
        for vector in (self.eye_world, self.mount_body):
            if np.shape(vector) != (3,) or not np.isfinite(vector).all():
                raise ValueError("Invalid tether endpoint")
        values = self.rest_length, self.stiffness, self.damping, self.force_limit
        if (not all(math.isfinite(x) and x >= 0 for x in values)
                or not self.rest_length or not self.force_limit):
            raise ValueError("Invalid tether parameters")

    def wrench(self, com_world, rotation, velocity_world, omega_body):
        """World force and moment about the moving COM. Never pushes."""
        arm = rotation @ self.mount_body
        delta = self.eye_world - (com_world + arm)
        distance = math.sqrt(float(delta @ delta))
        if not math.isfinite(distance):
            raise ValueError("Invalid tether geometry")
        if distance <= self.rest_length:
            return np.zeros(3), np.zeros(3)
        direction = delta / distance
        arm_cross = np.cross(arm, direction)
        # d(length)/dt = -direction dot (V + omega cross arm)
        extension_rate = -(direction @ velocity_world + arm_cross @ (rotation @ omega_body))
        if not math.isfinite(extension_rate):
            raise ValueError("Invalid tether velocity")
        tension = self.stiffness * (distance - self.rest_length) + self.damping * extension_rate
        tension = min(self.force_limit, max(0., tension))
        return direction * tension, arm_cross * tension
