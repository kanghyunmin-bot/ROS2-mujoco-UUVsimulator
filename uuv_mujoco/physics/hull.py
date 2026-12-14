"""Engine-independent hull loads in SI units. All moments refer to the COM."""

import numpy as np

from .hydrodynamics_math import added_mass_coriolis


def buoyancy_world(com, center, displaced_m3, density, gravity, torque_scale=1.0):
    """Return the vertical force and restoring moment about the world COM."""
    force = density * gravity * displaced_m3
    dx, dy, _ = center - com
    moment = np.zeros(3)
    if abs(torque_scale) > 1.e-9:
        moment[0] = dy * force * torque_scale
        moment[1] = -dx * force * torque_scale
    return np.array((0., 0., force)), moment


def diagonal_wrench(velocity, acceleration, linear, quadratic, added_mass):
    """Return body force and moment for submerged, already scaled coefficients.

    The six components use FLU axes, COM velocity relative to local water,
    then body angular velocity. Acceleration is the derivative in that frame.
    The caller owns the time history and the immersion and directional scales.
    """
    wrench = np.zeros(6)
    if np.any(added_mass > 1.e-9):
        wrench -= added_mass * acceleration
        wrench -= added_mass_coriolis(added_mass, velocity) @ velocity
    wrench -= linear * velocity
    wrench -= quadratic * np.abs(velocity) * velocity
    return wrench


def inertia_diagnostics(rigid, added):
    """Check physical inertia and the free acceleration feedback recurrence.

    For a constant external wrench with one-step delayed acceleration, the
    error propagates as -inv(rigid) @ added. A radius below one is necessary
    for decay in this test. It is insufficient for stability under contact.
    """
    matrices = []
    for value in (rigid, added):
        matrix = np.asarray(value, dtype=float)
        if matrix.shape == (6,):
            matrix = np.diag(matrix)
        if (matrix.shape != (6, 6) or not np.isfinite(matrix).all()
                or not np.allclose(matrix, matrix.T, atol=1e-12, rtol=1e-12)):
            raise ValueError("expected finite symmetric 6x6 inertia or six diagonal entries")
        matrices.append(matrix)
    mass, fluid = matrices
    if np.linalg.eigvalsh(mass)[0] <= 0 or np.linalg.eigvalsh(fluid)[0] < -1e-12:
        raise ValueError("rigid inertia must be positive definite and added mass passive")
    effective = mass + fluid
    np.linalg.cholesky(effective)
    radius = float(np.max(np.abs(np.linalg.eigvals(np.linalg.solve(mass, fluid)))))
    return effective, radius
