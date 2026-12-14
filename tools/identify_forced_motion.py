"""Fit passive single-DOF coefficients to externally supplied dynamic hull loads.

The CSV load must exclude propulsion, hydrostatics, fixture loads and dry rigid
inertia. Axes are COM-centered, body FLU. No vehicle configuration is modified.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

AXES = ("surge", "sway", "heave", "roll", "pitch", "yaw")


def load(path):
    with path.open(newline="") as f:
        rows = csv.DictReader(f)
        if rows.fieldnames != ["time_s", "velocity", "acceleration", "fluid_load"]:
            raise ValueError("Expected time_s,velocity,acceleration,fluid_load in SI units")
        data = np.array([list(map(float, row.values())) for row in rows])
    return data


def design(data):
    """F = bias - m_a a - d v - q |v|v, one uncoupled axis at a time."""
    if data.ndim != 2 or data.shape[1] != 4 or len(data) < 8 or not np.isfinite(data).all():
        raise ValueError("Need a finite N x 4 forced-motion record with at least eight rows")
    t, v, a, force = data.T
    if np.any(np.diff(t) <= 0) or not (v.min() < 0 < v.max() and a.min() < 0 < a.max()):
        raise ValueError("Increasing time and both signs of velocity and acceleration are required")
    return np.column_stack((-a, -v, -v * np.abs(v), np.ones_like(v))), force


def fit(training, validation):
    """Fit only the training input and report errors on a second excitation."""
    x, y = design(training)
    xv, yv = design(validation)
    if training.shape == validation.shape and np.array_equal(training[:, :3], validation[:, :3]):
        raise ValueError("Validation requires a different excitation")
    scales = np.linalg.norm(x, axis=0)
    scaled = x / scales
    beta, _, rank, singular = np.linalg.lstsq(scaled, y, rcond=None)
    if rank < x.shape[1] or singular[-1] / singular[0] < 1.e-6:
        raise ValueError("Forced motion does not distinguish inertia and drag coefficients")
    beta /= scales
    # Keep negative estimates visible. Do not silently clip them into a profile.
    def errors(matrix, observed):
        residual = matrix @ beta - observed
        return dict(samples=len(observed), rmse=float(np.sqrt(np.mean(residual**2))),
                    max_abs=float(np.max(np.abs(residual))))
    return dict(added_inertia=float(beta[0]), linear_damping=float(beta[1]),
                quadratic_damping=float(beta[2]), constant_load=float(beta[3]),
                scaled_condition_number=float(singular[0]/singular[-1]),
                coefficients_nonnegative=bool(np.all(beta[:3] >= 0)),
                training=errors(x, y), validation=errors(xv, yv),
                deployment_qualified=False)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("axis", choices=AXES)
    p.add_argument("training", type=Path)
    p.add_argument("validation", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--source", required=True, help="Experiment and preprocessing provenance")
    args = p.parse_args()
    if not args.source.strip():
        p.error("Supply provenance for the dynamic load and its preprocessing")
    result = fit(load(args.training), load(args.validation))
    rotational = args.axis in AXES[3:]
    result.update(axis=args.axis, source=args.source, load_unit="N m" if rotational else "N",
                  velocity_unit="rad/s" if rotational else "m/s",
                  added_inertia_unit="kg m^2" if rotational else "kg",
                  training_sha256=hashlib.sha256(args.training.read_bytes()).hexdigest(),
                  validation_sha256=hashlib.sha256(args.validation.read_bytes()).hexdigest())
    with args.output.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    main()
