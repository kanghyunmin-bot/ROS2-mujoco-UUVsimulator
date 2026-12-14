# Warp hull kernel validation

## Scope and equations

Validated on khm-ubuntu on 2026-12-14, from feature/simulator-only baseline
`ff51c74`, using Warp 1.20.1 and NumPy 1.26.4 on Ryzen 9 9950X3D and RTX 5080.
This is an opt-in numerical module. The production runtime remains selected by
its existing engine and hydrodynamic model settings.

`physics.warp_hydrodynamics.WarpHydrodynamicsBatch` consumes the existing
validated `DistributedHydrodynamicsConfig`. It ports the existing NumPy patch
motion, linear patch immersion, normal and skin drag, patch force limiting,
ellipsoid immersion and centroid, volume-weighted residual diagonal damping,
residual restoring torque, and aggregate dynamic-wrench safety scale. Buoyancy
is not scaled by dynamic force limits. Body positions and linear velocity are
at the body origin; output world-frame force and torque are about the supplied
body-fixed wrench reference, which can be the center of mass. Rotations are
proper world-from-body matrices. Each batch shares one vehicle config; separate
batches permit different vehicle geometries.

One kernel runs over vehicle/patch pairs and a second kernel reduces each
vehicle's loads. All state, static geometry, intermediate and output Warp arrays
are allocated once. Repeated `launch()` overwrites outputs without device array
allocation, state readback, or upload. Callers can assign or write the exposed
device input arrays. The convenience `assign()` validates and uploads changed
host arrays; it is outside the resident timing below. Currents and surface
heights are supplied per patch, with current at the wrench reference supplied
separately for residual damping. The caller owns environment sampling and its
cost. No fluid field solver or runtime integration is introduced.

The original fully submerged Newton probe now imports its unchanged force
kernel from `physics.warp_submerged`. Its independent NumPy reference remains
inside the probe.

## Numerical results

`tests/test_warp_hydrodynamics.py`: **9 passed**. CPU and CUDA use the same
float64 source kernels. Twelve vehicles include fully submerged, dry and
partially immersed states, arbitrary proper rotations, spatially varying
current and surface samples, nonzero wrench references, ellipsoid centroids,
residual damping/restoring, and both patch/aggregate safety limiting. Tests
compare force, torque, fraction and safety scale against the unchanged NumPy
implementation. Repeated launches preserve buffer addresses and outputs;
invalid state shape, nonfinite inputs and invalid rotation are rejected.

The separate numerical probe used 1, 32 and 256 vehicles, 105 patches each, seed
731 and the explicitly uncalibrated test fixture
`tests/fixtures/water_profiles.json:research_pool_distributed`. Maximum absolute
component differences across CPU/CUDA configurations were 3.98e-13 N in force,
3.02e-14 Nm in torque and 2.78e-15 in immersed fraction.

The reusable submerged kernel also passed the unchanged Newton integration
checks with native MuJoCo CPU and MJWarp CUDA: 13 isolated steps plus a
2,000-step trajectory, dt = 0.5 ms. CPU one-step peak linear/angular differences
were 3.34e-10 m/s and 1.41e-10 rad/s; CUDA differences were 9.16e-10 m/s and
2.08e-10 rad/s. One-second position differences were 3.36e-5 m (CPU) and
3.32e-5 m (CUDA). These are numerical agreement results, not hardware accuracy.

## Separate resident-kernel timing

CFD and replay were held until this short benchmark completed. Ten warmup
launches excluded compilation. Each Warp sample includes two Python kernel
launches and device synchronization. The NumPy reference processes vehicles
sequentially through its public evaluator, including input validation and result
construction. There were 100 Warp samples and 20 NumPy samples per size. All
measurements are batch wall time, in milliseconds.

| Vehicles x patches | Warp CPU P50 / P99 | Warp CUDA P50 / P99 | NumPy sequential P50 / P99 |
| --- | ---: | ---: | ---: |
| 1 x 105 | 0.0342 / 0.0372 | 0.0750 / 0.0847 | 0.1443 / 0.2860 |
| 32 x 105 | 0.1236 / 0.1339 | 0.0860 / 0.0899 | 4.7689 / 5.0312 |
| 256 x 105 | 0.7755 / 1.1290 | 0.1464 / 0.1556 | 39.3132 / 40.7770 |

For this resident workload, CPU was faster for one vehicle and CUDA was faster
for 32 and 256. This does not determine production engine selection: timings
exclude state transfer, field sampling, readback, rigid-body solving, sensors,
SITL, network and rendering. Float64 favors parity and is not a claim of optimal
GPU throughput. No integrated 2 kHz deadline or 600-second qualification is
established here. The production default profile disables distributed loads.

## Reproduction and raw evidence

Run from `/home/khm/UUV-SIM/main` using its existing Python 3.12 environment.

```bash
.venv/bin/python -m pytest -q tests/test_warp_hydrodynamics.py
.venv/bin/python tools/check_warp_hydro.py --mode numerics --output ../stage2-ff51c74/warp/numerics.json
.venv/bin/python tools/check_warp_hydro.py --mode timing --repeats 100 --output ../stage2-ff51c74/warp/timing.json
.venv/bin/python tools/check_newton_hydro.py --device cpu
.venv/bin/python tools/check_newton_hydro.py --device cuda:0
```

Raw JSON, per-sample timing and command logs are preserved under
`/home/khm/UUV-SIM/stage2-ff51c74/warp/`. Numerical results and timings are stored
in separate files. Full-suite and documentation checks are run by the
integration lane before publication.
