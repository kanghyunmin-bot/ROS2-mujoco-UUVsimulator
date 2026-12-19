"""Experimental transverse drag at the six fixed BlueROV2 Standard propellers."""

from collections.abc import Mapping, Sequence

import numpy as np

from physics.thruster_mapping import BLUEROV2_SERVO_MAP


class TransverseDiskDrag:
    """Dissipate local flow across powered disks, without modifying axial thrust.

    All geometry is in the body frame, in servo-map order. Controls must be
    signed newtons in the simulator's actuator order. Build again after a
    geometry, density or actuator mapping change. For steady uniform water
    the fluid flux scale of an ideal disk is sqrt(rho A |T| / 2). Applying
    that scale to transverse flow is an experimental model assumption.
    """

    def __init__(
        self, *, names: Sequence[str], actuator_ids: Mapping[str, int],
        sites_m: np.ndarray, com_m: np.ndarray, axes: np.ndarray,
        density: float, diameter_m: float, horizontal_gain: float, vertical_gain: float,
    ) -> None:
        if tuple(names) != BLUEROV2_SERVO_MAP or set(actuator_ids) != set(names):
            raise ValueError("Expected ordered Standard-six geometry and six actuator IDs")
        ids = np.asarray([actuator_ids[n] for n in names])
        if ids.dtype.kind not in 'iu' or not np.array_equal(np.sort(ids), np.arange(6)):
            raise ValueError("Expected a permutation of actuator IDs 0 to 5")
        sites = np.asarray(sites_m, dtype=float)
        com = np.asarray(com_m, dtype=float)
        axes = np.asarray(axes, dtype=float)
        if (sites.shape != (6, 3) or com.shape != (3,) or axes.shape != sites.shape
                or not all(np.isfinite(v).all() for v in (sites, com, axes))):
            raise ValueError("Expected finite mounts and center of mass")
        lengths = np.linalg.norm(axes, axis=1)
        if not np.allclose(lengths, 1., rtol=0., atol=1.e-7):
            raise ValueError("Use unit thrust axes including site rotation")
        if (not np.isfinite([density, diameter_m, horizontal_gain, vertical_gain]).all()
                or min(density, diameter_m) <= 0. or min(horizontal_gain, vertical_gain) < 0.):
            raise ValueError("Expected positive density and diameter and nonnegative gains")
        scale = diameter_m * np.sqrt(density * (np.pi / 8.))
        eye = np.eye(3)
        self._operators = np.empty((6, 36))
        for i, aid in enumerate(ids):
            axis = axes[i] / lengths[i]
            # H maps the COM twist to v + omega cross arm at the mount.
            h = np.column_stack((eye, np.cross(eye, sites[i] - com).T))
            lateral = (eye - np.outer(axis, axis)) @ h
            gain = horizontal_gain if i < 4 else vertical_gain
            self._operators[aid] = (-scale * gain * (lateral.T @ lateral)).ravel()
        if not np.isfinite(self._operators).all():
            raise ValueError("Unrepresentable disk operator")

    def wrench(self, nu_rel_body: np.ndarray, controls_n: np.ndarray) -> np.ndarray:
        """Return the additional fully wet body force and torque about the COM."""
        nu = np.asarray(nu_rel_body, dtype=float)
        thrust = np.asarray(controls_n, dtype=float)
        if (nu.shape != (6,) or thrust.shape != (6,)
                or not np.isfinite(nu).all() or not np.isfinite(thrust).all()):
            raise ValueError("Expected body twist and six motor forces")
        operator = np.sqrt(np.abs(thrust)) @ self._operators
        result = operator.reshape(6, 6) @ nu
        if not np.isfinite(result).all():
            raise ValueError("Invalid water-relative motion or motor forces")
        return result
