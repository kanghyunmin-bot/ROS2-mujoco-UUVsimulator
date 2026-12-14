# Synthetic forced sphere identification check

For an impermeable sphere translating through an unbounded, incompressible,
inviscid fluid initially at rest, potential flow gives an added mass of half
the displaced fluid mass. Its dynamic force is `-m_a * acceleration` and
the ideal steady-flow drag is zero. The derivation and assumptions are
described in [Brennen's added-mass reference](https://brennen.caltech.edu/fluidbook/basicfluiddynamics/unsteadyflows/addedmass/introduction.pdf).
This analytical check does not solve OpenFOAM and does not use real data.

The method fixes radius 0.1 m, density 1000 kg/m³ and a 12 s record. It
generates a two-frequency velocity trajectory and its exact acceleration,
then forms force directly from the analytical mass. The separate withheld
trajectory uses different frequencies, amplitudes and phases. The existing
`tools/identify_forced_motion.py` fits added inertia, linear and quadratic
damping and a constant offset using the training record alone, then scores the
withheld record. A single-frequency projection checks the acceleration
component and a force phase of -π/2 relative to velocity. A deliberately
collinear velocity and acceleration record must be rejected by the design
matrix rank check.

The sampling study keeps exact velocity and analytical force, estimates
acceleration with a centered finite difference, and removes endpoint samples.
It reports coefficient bias and withheld force RMSE at several time steps.
This isolates differentiation error under noise-free synthetic input. It does
not estimate CFD discretization error or uncertainty from physical sensors.
Nearly zero damping estimates may have either sign due to roundoff. The
reported `coefficients_nonnegative` field is a strict comparison and is not a
measurement-quality decision for this analytic zero-damping case.

Use a fresh directory outside the repository.

```bash
cd /home/khm/UUV-SIM/main
.venv/bin/python -m pytest -q tests/test_forced_sphere.py tests/test_identify_forced_motion.py
.venv/bin/python tools/check_forced_sphere.py /home/khm/UUV-SIM/stage3-cpu-b9e6db6/forced-sphere
.venv/bin/python tools/identify_forced_motion.py surge \
  /home/khm/UUV-SIM/stage3-cpu-b9e6db6/forced-sphere/training.csv \
  /home/khm/UUV-SIM/stage3-cpu-b9e6db6/forced-sphere/validation.csv \
  /home/khm/UUV-SIM/stage3-cpu-b9e6db6/forced-sphere/cli-fit.json \
  --source 'Synthetic ideal-fluid sphere; see results.json'
```

The results include the source and git revision, dirty-tree status, hashes of
both inputs, time steps, assumptions, fit diagnostics and sampling CSV. All
results remain synthetic. A real forced-motion study needs an independently
verified time-resolved flow solver, suitable mesh and time-step convergence,
separation of hydrostatic and dry-body forces, and a different validation
excitation. This sphere check supplies no BlueROV2 coefficient.
