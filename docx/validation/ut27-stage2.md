# UT27 experimental record · 14 December 2026

Paper 2041. BlueROV2 Standard, six T200s. Work started from `ff51c74` in the
simulator-only branch. Source, raw solver fields and measurement logs are
different artifacts. The machine-local evidence root is
`/home/khm/UUV-SIM/stage2-ff51c74` on khm-ubuntu. This directory is outside
the repository. Do not overwrite it when reproducing the experiments.

![Control, solver, sensor, calibration and batch paths](architecture-stage2.svg)

## What runs in the station

Newton 1.9.0 supplies the state and SolverMuJoCo advances the rigid system once
on CPU. Native MuJoCo 4.1.0 is separately selectable. MuJoCo fluid forces are
disabled on the custom load path. The site actuator applies the lever moment.
Only the separately configured shaft reaction and yaw corrections enter the
extra torque channel. Gravity remains with the rigid solver. Material mass is
separate from displaced volume. The electronics and battery tubes, end caps
and foam are optional approximations to sealed parts, normalized to preserve
existing full-submergence trim. No drag coefficient was inferred from that
volume. The scripts in this record use SI units and moments about the COM.

The default pool profile is `bluerov2_standard`. Research and Viser use
`bluerov2_cfd`. The new signed CFD coefficients and the existing DFKI fit are
offline hypotheses. No profile was promoted. Immersion, hydrostatic restoring
and the pressure and acoustic mounts use the same water environment. The
acoustic gate samples the mount at capture time. Dry sonar does not replay
missed pings. Loss of immersion invalidates DVL beams. IMU and pressure capture
schedules continue independently of ROS 2. The JSON plant feed stays at
400 Hz and external navigation remains in an inertial reference frame.

### Motor and hull checks

The standalone T200 takes PWM, voltage, dt, previous RPM, immersion and optional
signed axial speed. It returns RPM, signed thrust, shaft torque, current and
power. The empirically tabulated curves do not identify transient time
constants. The 0.04/0.06 s response and the axial-inflow rule remain priors.
Shaft gain defaults to zero. Electrical output is a table estimate, with no
calibrated dry propeller current model.

The same six-motor plant was evaluated over 990 input combinations with five
voltages, three water levels, three timesteps, inflow off/on and a signed
sequence with reversal. All RPM, control forces, current and power matched
`ff51c74`. Across 23 channels the maximum absolute difference was below
6 × 10⁻¹⁵, in moments. The separate 378-state hull replay had a maximum
force-component difference of 2.84 × 10⁻¹⁴ N. Raw arrays and the capture scripts
are in `core/`. These are numerical regression checks against a prior model.

| Six-motor update | Baseline P50 / P99 (ms) | Cached mounts P50 / P99 (ms) |
| --- | ---: | ---: |
| Inflow off | 0.15107 / 0.15829 | 0.04184 / 0.04511 |
| Inflow on | 0.27833 / 0.29543 | 0.16701 / 0.18145 |

Three alternating trials of 3,000 calls per cell, with 200 warmup calls per
trial, constant nonzero signed targets, 12.5 ms motor dt and the CFD profile.
These timings cover actuator updates only. See `core/time_motor.py`,
`core/run-motors.sh`, `core/motor-*.json` and `core/motor-compare.log`.

Diagonal and full-matrix inertia paths are opt-in. The energy and acceleration
tests exercise synthetic positive-semidefinite examples. A positive definite
effective inertia does not guarantee stability for delayed force feedback.
The code checks the free-motion spectral radius separately. The current
BlueROV2 added mass remains zero. A separate synthetic 1 kg heave test reproduced the expected acceleration
ratio within 0.5% on both CPU engines. The 200-step floor contact test
recovered upward with finite velocities and applied loads in both engines.
These bounded checks do not validate physical inertia coefficients or direct
rigid-inertia replacement. Generality has been tested
with synthetic pontoons and analytic shapes, not a second integrated AUV.

## CFD evidence and limits

We held the voxel boundary and computational domain fixed and subdivided the
inner bands with aspect-limited outer cells. Coarse geometry was rasterized
once per generation from the sorted hull meshes. The reference coordinates
and fluid mask hash match across all resolutions. The three-grid checks used
OpenFOAM v1912 simpleFoam, four ranks, the same GAMG pressure settings, water
density 1000 kg/m³, positive X flow of 0.5 m/s and 550 iterations. The last 50
iterations determine each mean. All three passed checkMesh with full topology
and geometry checks. Failed ungraded refinements and interrupted duplicate PCG
runs were retained outside the analysis.

| Inner spacing (mm) | Cells | Mean axial force (N) | Relative SD | Last two 50-step means, relative drift |
| ---: | ---: | ---: | ---: | ---: |
| 25.000 | 117,458 | 11.57828 | 0.000006 | 0.000003 |
| 12.500 | 587,032 | 11.55680 | 0.000799 | 0.004076 |
| 8.333 | 1,749,478 | 11.80594 | 0.000581 | 0.001596 |

The last two means differ by 2.11% relative to the finest grid, and the trend
is nonmonotonic. Neither an asymptotic order nor grid independence follows.
The older 19.27% comparison changed geometry and resolution together. It is
not an equivalent before/after test. This 25 mm voxel proxy encloses
0.027719 m³ and overcloses the open frame. Do not use that as displaced water
or as evidence of CAD fidelity. The pressure solver on the six signed sweeps
was PCG. A coarse GAMG rerun agreed within 0.000001 N for positive X at 0.5 m/s.

![Signed translation and held speed](drag-signed.svg)

Each axis and flow sign has three steady cases, 18 total. The magnitude model
is \(a|v|+b|v|^2\), with nonnegative least-squares fits at 0.25 and 0.75 m/s.
All cases reserve 0.5 m/s. Positive water flow on a fixed hull corresponds to
negative body-relative velocity. Each signed branch replaces the corresponding
diagonal entry before immersion and heave scaling. It cannot be added to a
second total-force CFD, matrix or distributed model. See the
[per-case force means and residual summaries](openfoam-signed.json)
and [grid checks](openfoam-grid.json). The complete force histories and logs
are stored in `cfd/grid1` and `cfd/gamg{1,2,3}`.

### Reproduction

Use an unused output location. This host contains a separate, working
OpenFOAM v1912 Debian build. The older Ubuntu build failed during MPI stream
initialization. The following commands run sequentially. Do not time the
station during CFD.

```bash
E=/home/khm/UUV-SIM/stage2-ff51c74
source "$E/cfd/foam-env.sh"
unset DISPLAY
p=.venv/bin/python
mkdir -p logs/repeat-cfd
cd_root=$PWD/logs/repeat-cfd
for n in 1 2 3; do
  "$p" tools/foam_hull.py "$cd_root/grid$n" --pitch .025 --near-hull --refinement "$n" --axes 0 --speeds .5 --pressure GAMG
  "$p" tools/foam_run.py "$cd_root/grid$n/0_0.5" --ranks 4 --pause-file "$cd_root/PAUSE"
done
"$p" -m tools.foam_screen "$cd_root/grid.json" --grid "$cd_root"/grid{1,2,3}/0_0.5
"$p" tools/foam_hull.py "$cd_root/signed" --pitch .025 --near-hull --axes 0 1 2 --directions 1 -1 --speeds .25 .5 .75
"$p" tools/foam_run.py "$cd_root"/signed/[012]_* --ranks 4 --pause-file "$cd_root/PAUSE"
"$p" -m tools.foam_screen "$cd_root/signed.json" --signed "$cd_root/signed" --baseline "$E/calibration/run2/standard.json" --candidate "$cd_root/candidate.json"
```

## Inverse calibration

The fixed objective averages squared normalized relative-depth and three-axis
body-rate errors, weighting depth and mean rate error equally, then weighting
1, 3, 5 and 10 s equally. The scales are 0.5 m and 0.2 rad/s. No position,
linear velocity or full attitude reference was inferred from pressure.
Each 10 s open-loop rollout starts with recorded pressure, attitude and body
rates, with zero assumed linear velocity. The motor inputs use time-ordered
PWM and voltage samples. All profiles share the same initialization.

Training used one window each from random, circle, 5m, 10m and 15m. Three
non-overlapping windows each from 7m, 12m, 14m and serpentine were used only
after selection was frozen. These logs have been examined before.
[The original eight candidates](calibration/calibration.md) include individual
CFD-axis swaps and heave scaling. The [separate feature study](calibration-ablation.md)
removes rotor lag or rotation damping, turns on the existing inflow prior,
or activates sealed displacement. Removing angular damping made the normalized
training score rise from 0.415 to 91.936 despite lower depth error. The
fully submerged windows cannot distinguish surface geometry.

For the new signed prior, use independent horizontal and vertical mixing
weights in {0, 0.5, 1} between the previous effective fit and the signed CFD
translation terms. Keep the fitted trim, motors and angular damping fixed.
The nine combinations and two standard-based controls make eleven candidates.
The minimum training score occurred at both weights zero. A 50% vertical blend
at zero horizontal weight raised the score from 0.1521 to 0.1691. Thus these
tests do not establish an advantage for mixing in CFD. The saved selection
precedes 36 regression windows. These runs collected accuracy only.
See [frozen candidate scores](translation-selection.json).

![DFKI relative-depth errors](depth-regression.svg)

| Profile | 1 s (m) | 3 s (m) | 5 s (m) | 10 s (m) | Contact steps |
| --- | ---: | ---: | ---: | ---: | ---: |
| Standard | 0.04389 | 0.11418 | 0.21631 | 0.55832 | 0 |
| Original CFD | 0.06433 | 0.17037 | 0.29862 | 0.72280 | 42 |
| Signed CFD on standard | 0.06325 | 0.16115 | 0.28404 | 0.68984 | 42 |
| Previous DFKI fit | 0.05804 | 0.14049 | 0.21148 | 0.34385 | 0 |

The original CFD row comes from `calibration/run2`. The other three are from
`calibration/blends1`. Matched standard and fitted rows reproduced the earlier
results. Relative to standard, the earlier fit reduced the 10 s error by
38.4% while increasing the 1 and 3 s errors. The fitted coefficients may
absorb tether, initialization and actuator errors. The two CFD profiles had
bottom contacts that confound free-water accuracy comparisons.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
p=.venv/bin/python
E=/home/khm/UUV-SIM/stage2-ff51c74
RAW=/home/khm/.codex/visualizations/2026/11/08/01a1ba82-9c72-7882-84e2-11ec030973c8/bluerov2-mujoco/data/raw
"$p" tools/calibrate_horizons.py "$RAW" logs/train
"$p" tools/refine_translation.py logs/train "$E/cfd/signed-profile.json" logs/blends --jobs 4
"$p" tools/axis_ablation_accuracy.py logs/train logs/ablation --measure-cost --extra-profile "$E/cfd/signed-profile.json"
```

## Execution boundaries

![Warp kernel timing](warp-batches.svg)

The [resident Warp study](warp_hydrodynamics.md) excludes host transfers.
Single-vehicle CPU performance was better in this kernel measurement. For
32 and 256 hulls, CUDA was faster. The [multi-world integration study](newton-worlds.md)
then coupled these kernels to Newton and MJWarp. At 32 worlds the captured
CUDA graph delivered 114,936 aggregate vehicle steps/s in a short, unpaced,
fully submerged experiment, without per-step observation export. [The nine engine-only trials](engines.md) read pose and
COM twist back to the host every step. The
[matched rate sweep](calibration-rates.md) overrides dt for unpaced replay.
It does not change the scene or qualify the 400 Hz FCU at 500 or 1,000 Hz.
A 2 kHz step is still the exact five-tick subdivision used by the station.

The instrumented 4,000-step trace is stored in `qualify/profile1/calls.txt`.
Newton issued 28,000 Warp launches. The solver's control, state export and
state import paths account for material inclusive time. There were 800 FCU
snapshots and 200 scheduled sonar updates. The hot path now casts the sonar
fan together using [MuJoCo multi-ray intersections](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-multiray).
The regression checks compare distances, hit IDs and weights to the individual
rays at multiple poses, fan sizes, angles and ranges. Profiler totals include
instrumentation overhead and overlapping call stacks. They are not wall-time
budget measurements. Python allocation counts, isolated GPU transfer cost and
interactive browser rendering time have not been separately qualified.


## Station evidence and reproduction

The [six paired station runs](station-trials.md) distinguish computation
cost from completion lateness. The station runner's zero exit status covers
the functional checks. The separate report checks the recorded revision,
recomputes timing directly from the binary step logs, validates the
controller tests and sensor observations, and checks sample coverage before
applying the performance targets.

Both CPU paths sustained 2,000 Hz and RTF 1.000 in every run. Neither met
the P99 or over-budget criteria. Native MuJoCo used less CPU and memory in
these local single-vehicle trials. Newton remains the default and native is
available explicitly. No control or sensor rate was reduced to improve timing.

## Prior work and claim scope

- [von Benzon et al.](https://www.mdpi.com/2077-1312/10/12/1898)
  describe a BlueROV2 simulator with Fossen dynamics and actuator modeling.
  [Ng and Krieg](https://www.mdpi.com/2076-3417/14/17/7453) report physical
  yaw identification and ArduSub SITL validation. Those elements have prior art.
- [Morgan et al.](https://arxiv.org/abs/2603.06548) report constrained moving-horizon
  identification and measured update cost on a BlueROV2 Heavy manipulator
  system. Their estimation window differs from this study's forward rollout
  objective. Both use measurements to constrain an underwater dynamics model.
- [Stonefish](https://arxiv.org/abs/2502.11887v2) combines hydrodynamics,
  actuators and sonar. [Gazebo Sim 9](https://gazebosim.org/api/sim/9/theory_hydrodynamics.html)
  documents current-relative damping and added mass. The latter reference
  does not specify the behavior of the installed Gazebo Sim 8 release.
- [OceanSim](https://umfieldrobotics.github.io/OceanSim/) emphasizes optical
  and acoustic perception. [MarineGym](https://arxiv.org/abs/2503.09203)
  studies parallel rollout throughput. Those metrics have different workload
  boundaries from a single SITL-controlled vehicle.

The defensible paper contribution is a reproducible connection between
rollout error, measured computation budgets and the behavior of a complete
controller and sensor loop. A first implementation, physical superiority and
hard real-time operation are not established by this record.

### Measured feature costs

![Training error and computation per feature](feature-costs.svg)

The [35-window isolated study](feature-costs.md) repeats the same five frozen
training starts over seven variants, including the signed prior. Each row
contains 49,500 timed physics steps after the per-window warmup. For this
1 ms replay, apply the exploratory 0.5 ms P99 ceiling and strictly less than
1% above 0.5 ms. Six variants pass. The previous fit has the lowest training
objective among them (P99 0.4394 ms, 0.182% over budget). Inflow improves
the standard model's training objective from 0.4151 to 0.3693 and raises P99
from 0.4258 to 0.5740 ms. It remains disabled. The original, shared-host
eight-candidate screen had no feasible row. Host load and the changed code
prevent treating the difference as an optimization effect.

### Forced motion

`tools/identify_forced_motion.py` fits one translational or rotational axis
at a time. Supply an externally measured or computed COM-centered FLU dynamic
load with hydrostatic, fixture, propulsion and dry-inertia terms already
removed. Required CSV columns are `time_s,velocity,acceleration,fluid_load`.
Use SI units, angular rates in rad/s, angular acceleration in rad/s² and
moments in N m. The linear model uses a constant bias plus the negatives of
acceleration, velocity and absolute velocity times velocity. It rejects a
steady input and rank-deficient excitation, retains negative estimates as
diagnostics and never modifies a vehicle. Use a separate excitation for
evaluation. Analytic tests do not supply physical BlueROV2 parameters.

```bash
.venv/bin/python tools/identify_forced_motion.py yaw train.csv check.csv fit.json --source "Run IDs and preprocessing record"
```

### External readiness

The [common net wrench study](wrench-replay.md) ran three times each on
Stonefish, Gazebo and Isaac Sim after the installation checks below. Each
integrated a matching reduced rigid body over 2,000 samples. These numerical
residuals compare integrators and exclude the native underwater models.

The Stonefish 1.5 console check simulated 1,000 steps of a sphere over 2 s.
The available BlueROV2 scenario has eight actual thruster definitions and
different PWM scaling. The isolated Gazebo Sim 8.15.0 Docker image ran five
empty-world iterations. The separate Isaac Sim 6 installation started and
completed ten headless updates. The older OceanSim source tree has a missing
Kit runtime target. Startup of a separate version does not validate that
extension. See `comparison/external/readiness.md`, `comparison/inventory.md`,
`comparison/gazebo-install.log` and `comparison/isaac-install.log`. The old
published-model trajectories use different actuators and time steps and
include data used in fitting. No matched external RMSE or resource ranking
is inferred from those records or these installation checks.
