"""Verify one-axis force identification with an analytical potential-flow sphere.

All loads are synthetic. This is neither a CFD simulation nor a measurement.
"""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.identify_forced_motion import fit  # noqa: E402


def sphere_added_mass(radius_m, density_kg_m3):
    """Return the added mass of a sphere in unbounded ideal flow [kg]."""
    if not (math.isfinite(radius_m) and radius_m > 0 and math.isfinite(density_kg_m3) and density_kg_m3 > 0):
        raise ValueError("radius and density must be finite and positive")
    return 2. * math.pi * density_kg_m3 * radius_m**3 / 3.


def motion(dt, mass, *, validation=False, differentiated=False):
    """Produce synthetic time, velocity, acceleration and ideal-fluid load."""
    if not (math.isfinite(dt) and 0 < dt <= .25 and math.isfinite(mass) and mass > 0):
        raise ValueError("invalid time step or added mass")
    # Evaluation lasts exactly 12 seconds on each sampling grid. Independent
    # amplitudes, frequencies and phases distinguish the withheld motion.
    n = round(12. / dt)
    if not math.isclose(n * dt, 12., rel_tol=0., abs_tol=1e-10):
        raise ValueError("time step must divide the 12-second duration")
    t = np.arange(n + 1) * dt
    components = ((.27, 1.1, .2), (.12, 2.3, -.4)) if not validation else ((.19, 1.7, 1.1), (.08, 3.1, .6))
    velocity = sum(amplitude * np.sin(omega * t + phase) for amplitude, omega, phase in components)
    acceleration = sum(amplitude * omega * np.cos(omega * t + phase) for amplitude, omega, phase in components)
    force = -mass * acceleration
    if differentiated:
        # Exclude endpoint approximations to isolate centered differences.
        acceleration = (velocity[2:] - velocity[:-2]) / (2. * dt)
        t, velocity, force = t[1:-1], velocity[1:-1], force[1:-1]
    return np.column_stack((t, velocity, acceleration, force))


def phase_check(mass):
    """Fit sine and cosine force components for an independent sinusoid."""
    omega, amplitude = 1.7, .2
    t = np.arange(0., 12., .01)
    basis = np.column_stack((np.sin(omega * t), np.cos(omega * t), np.ones_like(t)))
    velocity = amplitude * basis[:, 0]
    force = -mass * amplitude * omega * basis[:, 1]
    coeff = np.linalg.lstsq(basis, force, rcond=None)[0]
    predicted = basis @ coeff
    return {"omega_rad_s": omega, "velocity_amplitude_m_s": amplitude,
            "force_sine_n": float(coeff[0]), "force_cosine_n": float(coeff[1]),
            "force_phase_relative_velocity_rad": float(math.atan2(coeff[1], coeff[0])),
            "expected_phase_rad": -math.pi / 2,
            "force_amplitude_n": float(math.hypot(coeff[0], coeff[1])),
            "expected_force_amplitude_n": mass * amplitude * omega,
            "fit_rmse_n": float(np.sqrt(np.mean((predicted - force)**2))),
            "velocity_force_mean_power_w": float(np.mean(velocity * force)),
            "note": "Finite window does not contain an integer number of periods; mean power need not be zero."}


def write_rows(path, data):
    with path.open("x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("time_s", "velocity", "acceleration", "fluid_load"))
        writer.writerows(data.tolist())


def generate(output):
    mass = sphere_added_mass(.1, 1000.)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    training, validation = motion(.01, mass), motion(.01, mass, validation=True)
    result = fit(training, validation)
    write_rows(output / "training.csv", training)
    write_rows(output / "validation.csv", validation)
    sampling = []
    for dt in (.01, .02, .05, .1, .2):
        estimate = fit(motion(dt, mass, differentiated=True), motion(dt, mass, validation=True, differentiated=True))
        sampling.append({"dt_s": dt, "added_inertia_kg": estimate["added_inertia"],
                         "relative_mass_bias": estimate["added_inertia"] / mass - 1.,
                         "validation_rmse_n": estimate["validation"]["rmse"],
                         "linear_damping_n_s_m": estimate["linear_damping"],
                         "quadratic_damping_n_s2_m2": estimate["quadratic_damping"],
                         "scaled_condition_number": estimate["scaled_condition_number"]})
    with (output / "sampling.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(sampling[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(sampling)
    deficient = training.copy()
    deficient[:, 2] = deficient[:, 1]
    try:
        fit(deficient, validation)
    except ValueError as error:
        rejected = str(error)
    else:
        raise RuntimeError("rank-deficient excitation unexpectedly accepted")
    git = lambda *args: subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()
    report = {"created_utc": datetime.now(timezone.utc).isoformat(), "revision": git("rev-parse", "HEAD"),
              "working_tree_status": git("status", "--short"), "device": "CPU", "solver": "analytical potential flow",
              "source": "https://brennen.caltech.edu/fluidbook/basicfluiddynamics/unsteadyflows/addedmass/introduction.pdf",
              "radius_m": .1, "density_kg_m3": 1000., "analytical_added_mass_kg": mass,
              "training_dt_s": .01, "duration_s": 12., "random_seed": None, "repeats": 1,
              "exact_kinematics_fit": result, "phase_check": phase_check(mass),
              "rank_deficient_case_rejected": rejected, "sampling": sampling,
              "training_sha256": hashlib.sha256((output / "training.csv").read_bytes()).hexdigest(),
              "validation_sha256": hashlib.sha256((output / "validation.csv").read_bytes()).hexdigest(),
              "limitations": ["Synthetic analytical method check, not OpenFOAM or physical data.",
                              "Unbounded ideal fluid, no viscosity, free surface, boundaries or drag.",
                              "Train and validation are distinct excitations generated by the same equation.",
                              "Sampling study uses exact velocity and force, centered-difference acceleration, and no noise.",
                              "A negative near-zero damping estimate can occur from floating-point rounding.",
                              "Does not qualify any vehicle-specific model or added-mass value."]}
    (output / "results.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New output directory")
    args = parser.parse_args()
    report = generate(args.output)
    print(f"Analytical added mass {report['analytical_added_mass_kg']:.9g} kg")
    print(f"Withheld RMSE {report['exact_kinematics_fit']['validation']['rmse']:.9g} N")


if __name__ == "__main__":
    main()
