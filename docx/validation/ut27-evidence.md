# UT27 contribution and evidence audit

Reviewed on 14 December 2026 for Paper 2041. The local evidence reviewed here
belongs to baseline `b9e6db626fe24d56840bf17fe453f02efc561941` and the revisions
identified by its experiment records. This audit adds literature review and
an experiment readiness assessment. It contains no new simulation, CFD,
hardware measurement or performance result. Later implementation work needs
its own revision and experiment manifest.

## Contribution boundaries

| Proposed contribution | Relevant prior work | Evidence needed for the UUV-SIM claim |
| --- | --- | --- |
| Shared CPU/GPU underwater model | MarineGym already reports GPU hydrodynamics. OceanScale declares a Newton/Warp underwater implementation. | A common parameter definition, explicit frame and force contracts, module parity, trajectory errors and precision effects on the implemented paths. |
| Physics-informed multi-horizon calibration | BlueROV2 identification, physically constrained moving-horizon estimation and unseen-trajectory prediction have published precedents. | A frozen forward-rollout objective over 1/3/5/10 s, documented priors, training-only selection and separately identified reused regression recordings. |
| Computation-constrained model selection | Existing simulators and identification studies report computation costs. | The same candidates evaluated for accuracy and tail computation time, a declared budget, a frozen selection rule and a complete-loop check of the selected configuration. |
| Hardware-aware controller loop | ArduSub SITL and external JSON physics interfaces already exist. | Causal PWM-to-physics-to-sensor timing, transfer volume, synchronization cost, missed deadlines and sensor continuity for CPU and CUDA on this workstation. |

These are contribution candidates. The reviewed sources establish substantial
prior work and do not establish a priority claim for any proposed contribution.
The strongest current framing is an integrated implementation with reproducible
numerical and timing evidence. Each completion claim should name its tested
workload and remaining limitations.

### Primary research

Von Benzon et al. describe a BlueROV2 benchmark with Fossen dynamics, a dynamic
thruster model, buoyancy, constant current, tether forces and experimental
validation. This is direct precedent for the vehicle and actuator modeling
components. [An Open-Source Benchmark Simulator, 2022](https://www.mdpi.com/2077-1312/10/12/1898).

Ng and Krieg report measured improvements to a BlueROV2 Heavy model and
ArduSub SITL validation. Controller integration and experimentally informed
BlueROV2 simulation therefore have established precedent.
[Modifications to ArduSub, 2024](https://www.mdpi.com/2076-3417/14/17/7453).

MarineGym reports an Isaac Sim GPU hydrodynamics plugin, several vehicle
models and parallel reinforcement-learning rollouts. Its reported aggregate
throughput has its own model, hardware and workload scope. A comparison with
UUV-SIM requires executing matching workloads.
[MarineGym, arXiv:2503.09203v1](https://arxiv.org/abs/2503.09203v1).

OceanSim focuses on physics-based underwater image and sonar rendering using
GPU acceleration. Its perception results provide a useful sensor comparison
context when camera or imaging-sonar fidelity is measured.
[OceanSim, arXiv:2503.01074v2](https://arxiv.org/abs/2503.01074v2).

The 2025 Stonefish paper describes hydrodynamic, thruster and sonar extensions,
including support for additional sensors and tethered operations. These
capabilities need to be considered when describing platform scope.
[Stonefish, arXiv:2502.11887v2](https://arxiv.org/abs/2502.11887v2).

Morgan et al. use moving-horizon estimation and physical consistency
constraints for a BlueROV2 Heavy with a manipulator. Their estimation horizon
differs from UUV-SIM's forward-rollout scoring across several prediction
durations. The broader use of physical constraints and measured data has
prior art. [Uncertainty-Aware Adaptive Dynamics, arXiv:2603.06548v1](https://arxiv.org/abs/2603.06548v1).

Panetsos and Kyriakopoulos report excitation trajectory design and evaluate
identified underwater dynamics using forward predictions on previously unseen
trajectories. This supports treating excitation and independent trajectory
validation as separate requirements.
[Optimal Excitation Trajectories, arXiv:2609.16786v1](https://arxiv.org/abs/2609.16786v1).

Wang et al. report CFD-derived force and moment fields, coupled added inertia,
held-out CFD checks and whole-body MPC in Stonefish. CFD-informed analytical
hydrodynamics and its control application have additional recent precedent.
[Differentiable Hydrodynamics, arXiv:2611.25373v1](https://arxiv.org/abs/2611.25373v1).

The 2026 items above were checked as preprints. Their publication status and
any later versions should be checked again when preparing the final references.

### Official model and interface documentation

Fossen's formulation combines rigid-body and added inertia, Coriolis terms,
damping and hydrostatics. Its symmetry, skew-symmetry and passivity properties
provide reference invariants for numerical tests. Coordinate and reference
point transformations remain part of the implementation contract.
[Fossen's Marine Craft Model](https://www.fossen.biz/html/marineCraftModel.html).

MuJoCo documents phenomenological fluid models enabled by density and viscosity.
A custom hydrodynamics experiment should record native fluid settings to make
the applied force sources auditable.
[MuJoCo fluid forces](https://mujoco.readthedocs.io/en/stable/computation/fluid.html).

ArduPilot documents a JSON/UDP interface for external physics backends. The
current page also describes optional free-running behavior. Actual timing
semantics must be checked against the locally pinned ArduPilot version.
[ArduPilot JSON interface](https://ardupilot.org/dev/docs/sitl-with-JSON.html).

The Gazebo Sim 8 documentation currently identifies itself as 8.16.0 and
describes implicit added mass through SDF, current-relative damping and an
added-mass Coriolis correction. The baseline installation is 8.15.0, so those
details require release-specific confirmation before a matched native-model
comparison. [Gazebo Sim 8 hydrodynamics](https://gazebosim.org/api/sim/8/theory_hydrodynamics.html).

### Additional software precedent

The OceanScale maintainer README identifies a source alpha using Newton and
Warp, with a CUDA Fossen hover demonstration. This is a directly relevant
software claim, with no independent performance or physical validation
performed in this audit. Its alpha scope should remain explicit in related
work. [OceanScale project README](https://github.com/oceanworldlabs/oceanscale).

## Baseline evidence available locally

The source index is [the stage-2 experimental record](ut27-stage2.md).
Full raw evidence remains under `/home/khm/UUV-SIM/stage2-ff51c74`.
The following statements summarize that existing record.

| Evidence | Recorded scope | Remaining gap |
| --- | --- | --- |
| CPU station trials | Six 600 s windows, actual local SITL, Zenoh and sensors, 2 kHz and RTF 1.000 | Neither CPU engine met the fixed P99 and computation-budget targets. Motion checks were concentrated near startup. |
| CPU engine throughput audit | Three 20,000-step runs per engine and revision, CFD profile, Zenoh and sensors | Unpaced execution excludes SITL and rendering. It cannot qualify complete-loop deadlines. |
| T200 regression | 990 combinations and 23 outputs against the earlier implementation | Numerical agreement preserves the prior model. Transient and inflow parameters still require physical identification. |
| GPU resident integration | Fully submerged, diagonal damping, fixed direct site forces, CUDA graph and independent worlds | T200, CPU SITL, sensors, surface clipping and per-step observations are outside this measured workload. |
| Signed CFD | Eighteen steady translation cases and a three-grid positive-X study | The voxel proxy overcloses the frame. Force convergence is nonmonotonic. Added inertia and rotational damping remain unidentified. |
| DFKI calibration | Frozen training runs and separately scored reused regression windows | No new independent motion reference was acquired. Pressure and body rates do not provide complete 6-DOF ground truth. |
| External wrench replay | Three repeats of 2,000 identical net-load samples on each external engine | Rigid integration residuals exclude native underwater physics, sensors and controllers. |

The mode audit stores Native MuJoCo throughput changing from 9,679.4 to
10,415.0 steps/s and Newton CPU from 3,101.0 to 3,183.9 steps/s.
The corresponding recorded gains are 7.60% and 2.67%.
See `mode-audit-b9e6db6/audit.json` under the raw evidence root. These values
are inherited measurements from the baseline audit.

The GPU graph study reports medians of 3,815, 30,062 and 114,936 aggregate
vehicle steps/s for 1, 8 and 32 worlds. Its float64 hydro computation feeds
float32 Newton state and loads. The detailed workload and error checks are
in [Newton multi-world integration](newton-worlds.md). Host readback on every
step is a separate workload in [the engine comparison](engines.md).

## CFD and identification readiness

The working OpenFOAM environment is recorded in
`/home/khm/UUV-SIM/stage2-ff51c74/cfd/foam-env.sh`. It selects the existing
v1912 distribution under `main/logs/foam/book/dist/usr`. The installed
`snappyHexMesh` executable exists. Its presence establishes tool availability.
This audit did not generate or validate a new surface mesh or dynamic case.

The three-grid input manifest records a fixed geometry hash and a
0.02771875 m³ closed voxel screening proxy. Refined grid force means are
11.578276, 11.556804 and 11.805942 N. The last two differ by 2.11% and
do not establish grid independence. Read `cfd/mesh-screen.json` and the
per-case `input.json`, `check.log`, `execution.json` and force histories
before reusing a coefficient.

Current split visual meshes are in
`uuv_mujoco/assets/bluerov2_standard/body_material_*.obj`.
Additional historical split STL assets exist under
`/home/khm/robotics/underwater/uuv-bluerov2-standard/uuv_mujoco/current/assets/urdf_full/meshes_split`.
These are candidate geometry inputs. Their filenames do not establish
watertight sealed components, preserved frame openings or CFD suitability.
A new surface workflow needs explicit component selection, topology checks
and the same reference boundary across mesh refinements.

The existing forced-motion estimator consumes COM-centered FLU fluid loads
with hydrostatics, fixture, propulsion and dry-inertia loads removed. It
fits one axis using acceleration, velocity, quadratic velocity and bias.
Its synthetic checks establish estimator behavior. No new measured or CFD
forced-motion dataset was found in the reviewed stage-2 evidence.
The reproduction command is documented in [the stage-2 record](ut27-stage2.md#forced-motion).
Use a separate excitation for evaluation and retain rank and conditioning
diagnostics before proposing a nonzero vehicle coefficient.

## Matched external experiments

The current runnable common-load experiment is described in
[wrench replay](wrench-replay.md). It can reproduce a four-engine rigid
integration comparison in a fresh destination. The external models receive
the same saved world wrench and integrate their own state.

The existing Stonefish installation is under
`/home/khm/robotics/u0/u0env/build/stonefish_install`.
The stage-2 readiness record identifies an active eight-thruster scenario
and a PWM conversion different from UUV-SIM's T200 model. A matched Standard6
comparison needs a new six-thruster adapter and an audited vehicle manifest.
The library itself already ran the bounded baseline headless checks.

Gazebo uses `local/bluerov2-gazebo:jazzy` with Sim 8.15.0. Historical replay
uses a different timestep and a direct linear PWM-to-force conversion.
Its stored trajectories can reproduce historical figures, with those
conditions disclosed. A new matching native-physics comparison requires
equivalent vehicle, actuator, current and timing settings.

Isaac Sim has a separately working environment at
`/home/khm/robotics/IsaacLab/env_isaaclab`. The existing prescribed-wrench
adapter exercises CPU PhysX integration. A comparison of native underwater
physics requires a verified hydrodynamics adapter. The older OceanSim
checkout under `/home/khm/robotics/oceansim_ws` has a separately recorded
Kit-runtime blocker. Its status is independent of the working Isaac Sim
installation.

For execution cost, freeze mass, inertia, COM/COB, six thruster transforms,
actuator curves, water parameters, collision geometry, initial state,
timestep, warmup and output cadence. Check equilibrium, actuator signs and
one-step forces before timed runs. Measure headless physics first and add
identical sensors, local SITL and rendering as separately named workloads.
Native-model accuracy additionally needs the same measured reference and
documented differences in each platform's model assumptions.

## Reproduction and completion evidence

Existing commands are indexed in [the stage-2 record](ut27-stage2.md),
[engine comparison](engines.md), [multi-world study](newton-worlds.md),
[station trials](station-trials.md) and [wrench replay](wrench-replay.md).
Use unused output directories and keep performance acquisition separate
from CFD, compilation and calibration workloads.

A new result should include the full Git revision, dirty-tree status,
solver and package versions, actual device, profile and configuration hashes,
input provenance, timestep, warmup, repetitions, measurement boundaries,
precision, sensor cadence and known limitations. Save raw CSV/JSON separately
from the publication figures. Preserve failed attempts with their exclusion
reason. The authoring of this audit does not change any implementation or
experiment completion status.
