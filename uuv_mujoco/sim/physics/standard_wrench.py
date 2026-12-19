"""Offline Standard-six force and torque reconstruction at the center of mass."""

from collections.abc import Mapping, Sequence
import math

import numpy as np

from physics.t200 import _reaction_torque
from physics.thruster_mapping import BLUEROV2_SERVO_MAP


def standard_wrench_basis(
    *,
    names: Sequence[str],
    sites: np.ndarray,
    axes: np.ndarray,
    com: np.ndarray,
    spins: Mapping[str, float],
    yaw_scales: Mapping[str, float],
    reaction_gain_m: float,
) -> np.ndarray:
    """Map signed actuator newtons to FLU force and COM torque by right multiplication.

    Sites and COM are in the same body frame, in meters. Axes include site
    rotation. Pass actual propeller spin signs, not servo or ESC directions.
    The first four geometric yaw moments alone receive the yaw correction.
    Never add these reconstructed loads on top of the solver's site forces.
    """
    if (tuple(names) != BLUEROV2_SERVO_MAP or set(spins) != set(names)
            or set(yaw_scales) != set(names[:4])):
        raise ValueError("Expected ordered Standard-six channels and four horizontal yaw scales")
    positions = np.asarray(sites, dtype=float)
    directions = np.asarray(axes, dtype=float)
    center = np.asarray(com, dtype=float)
    if (positions.shape != (6, 3) or directions.shape != (6, 3) or center.shape != (3,)
            or not all(np.isfinite(a).all() for a in (positions, directions, center))
            or not np.allclose(np.linalg.norm(directions, axis=1), 1., rtol=0., atol=1.e-7)):
        raise ValueError("Expected finite geometry with body-frame unit directions")
    if (not math.isfinite(reaction_gain_m) or reaction_gain_m < 0.
            or any(s not in (-1., 1.) for s in spins.values())
            or any(not math.isfinite(v) or v < 0. for v in yaw_scales.values())):
        raise ValueError("Invalid spin, shaft gain or horizontal yaw scale")
    moment = np.cross(positions - center, directions)
    moment[:4, 2] *= [yaw_scales[n] for n in names[:4]]
    torque = np.array([_reaction_torque(1., spins[n], reaction_gain_m) for n in names])
    moment += torque[:, None] * directions
    if not np.isfinite(moment).all():
        raise ValueError("Unrepresentable moment")
    return np.column_stack((directions, moment))
