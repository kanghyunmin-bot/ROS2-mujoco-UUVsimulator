---
name: bluerov2-physics
description: Change or validate BlueROV2 CAD collision, buoyancy, T200 dynamics or CPU and CUDA physics parity.
---

# Bluerov2 Physics

Read `context/project/architecture.md` and `context/project/validation.md`, then trace the requested path through `uuv_mujoco/sim/physics/blue_collision.py`, `blue_displacement.py`, `uuv_mujoco/physics/warp_displacement.py` and `newton_cuda_step.py`. Preserve scene registration, frame conventions, six-motor mapping and prior profiles. Separate collision geometry from sealed displacement. Do not invent measured coefficients, mass, rotor speeds or added mass.

Run focused tests from `tests/test_blue_collision.py`, `tests/test_blue_displacement.py`, `tests/test_warp_displacement.py` and `tests/test_warp_vehicle_hull.py`. For the optional fine grid or body inputs include `tests/test_blue_refinement.py` and `tests/test_blue_mass_properties.py`. For a behavior change, use `tools.vehicle_trial` with matched inputs, scenes, profiles, timestamps and initial state on available devices. Assess contacts and rigid states as well as wrench differences. A CUDA-unavailable run must be reported as such. If parity fails, keep the outputs, isolate the first divergence and repeat after a fix. Report projected geometry coverage as a fit to the sampled projection. For an experiment draft use `make agent-report KIND=experiment` and `templates/experiment.md`.
