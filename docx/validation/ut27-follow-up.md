# UT27 follow-up measurements

Paper 2041 · 14–15 December 2026 KST · Ubuntu 24.04 · Ryzen 9 9950X3D · RTX 5080

**The experimental refit reduced 10 s relative-depth RMSE from 0.34385 to
0.30075 m on previously analyzed DFKI recordings. All nine 600 s station
trials sustained 2,000 Hz, completed the maneuver checks and disarmed.
Zero trials met the 0.5 ms computation target.** The station still uses
its existing CFD profile. The refit remains an offline candidate.

The [previous report](ut27-gpu.md) preserves the original experiments and
[model equations](ut27-model.md). The new code keeps the default CPU mode,
supports the same vehicle and adds a bounded CUDA inertia experiment.
All station communication was local. No vehicle was connected.

## Measured motion and residuals

![Cumulative RMSE and signed depth residuals](ut27-data/follow-up/depth.svg)

The training split contains random, circle, 5m, 10m and 15m. Each recording
contributed three 10 s windows starting at fractions 0, 1/3 and 2/3 of the
common channel duration. We replayed 29 candidates on native MuJoCo, 435
windows in total. The objective equally weights cumulative 1, 3, 5 and
10 s errors. Within each horizon it averages the squared relative-depth
RMSE divided by (0.5 m)² and the mean squared body-rate RMSE divided by
(0.2 rad/s)². The parallel search contributed no timing evidence.

For starts with at least five pressure samples spanning at least 0.4 s in
the preceding 0.8 s, the intervention estimates world vertical speed from a
linear pressure slope. It rotates that component into the release frame
using the most recent attitude. It uses zero otherwise. This estimate
includes sensor-mount motion, filtering and pressure noise. Horizontal
speed is unknown and set to zero. The control row with this initialization
alone isolates its contribution.

The grid interpolated the prior vertical linear and quadratic damping
toward the standard model at weights 0, 0.25 and 0.5. It shifted the
buoyancy scale by −0.005, 0 or +0.005 and multiplied the two vertical
thruster gains by 0.9, 1 or 1.1. The selected values were 0.25, −0.005
and 1.1 respectively. Two parameters reached the edge of the search
range. These effective changes cannot identify individual physical
coefficients. The earlier signed CFD mixing result remains unchanged.

The training minimum was fixed before regression replay. The SHA-256 of
`freeze.json` is `3686e19c5e1805a0ec9c07de393dd86fb6065eaefef754172905a89dd8b75e4a`.
Serial Newton CPU confirmation used the same 1 ms physical step on the
training and regression recordings. The training score fell from 0.40879
to 0.40045. Candidate P99 was 0.4343 ms for 148,500 training steps
excluding the first 100 steps of each window, sensor generation and
transport. This offline cost excludes the live controller.

| Relative-depth RMSE (m) | 1 s | 3 s | 5 s | 10 s |
| --- | ---: | ---: | ---: | ---: |
| Standard | 0.04389 | 0.11418 | 0.21631 | 0.55832 |
| Previous fit | 0.05804 | 0.14049 | 0.21148 | 0.34385 |
| Previous fit with causal velocity only | 0.04335 | 0.12618 | 0.20018 | 0.33889 |
| Refit with causal velocity | 0.03713 | 0.11046 | 0.17890 | 0.30075 |

All results in the table use the same 12 regression windows. The pooled
10 s error decreased by 12.5% against the previous fit and 46.1% against
standard. Trial-level comparisons to the previous fit were 0.49553 to
0.42905 m on 7m, 0.32211 to 0.26738 m on 12m, **0.27006 to 0.28168 m
on 14m** and 0.22517 to 0.16396 m on serpentine. The four recordings
were already used in earlier work. No independent generalization claim
is warranted.

Signed depth error is simulated minus recorded pressure, with each
window's first pressure residual removed, divided by 1,000 kg/m³ times
9.80665 m/s². Positive means deeper. Across 1,200 captures, the new
mean is −0.04328 m, population standard deviation 0.29762 m, mean
absolute error 0.20597 m and 95th percentile absolute error 0.70423 m.
The previous mean was −0.07109 m. The 10 s RMSE includes all samples
through 10 s. It is distinct from the error at the final sample.
Absolute pressure RMSE was 2,967 Pa.

| 10 s observable | Previous fit | Refit |
| --- | ---: | ---: |
| Body rates x / y / z RMSE (rad/s) | 0.1430 / 0.1935 / 0.3008 | 0.1438 / 0.1938 / 0.3007 |
| Roll / pitch / yaw RMSE (rad) | 0.1031 / 0.1903 / 0.8631 | 0.1076 / 0.1913 / 0.8622 |
| Rotation geodesic RMSE (rad) | 0.8880 | 0.8868 |

Rate errors use the delivered simulated gyro in FLU against interpolated
onboard rates. Attitude compares simulated free-joint orientation at 100 Hz
to spherically interpolated onboard orientation, with wrapped Euler
differences and a sign-invariant rotation magnitude. The geodesic
magnitude is nonnegative. Roll and pitch errors increased slightly and
yaw remains large. The onboard pressure and attitude estimates are
proxies. No external position or velocity error is inferred.

The [full motion table](ut27-data/follow-up/motion.csv) includes 720
rows, with pooled and trial-level errors for all four models and
horizons. The [signed residuals](ut27-data/follow-up/depth-residuals.csv)
give the time and error for each point in the right panel. Both tables
are also available in JSON. [Calibration metadata](ut27-data/follow-up/calibration.json)
contains the grid hashes, source manifest, selected coefficients, scores
and serial timing. Project profiles are unchanged.

## Full closed loop

![Three repeated station trials per mode](ut27-data/follow-up/latency.svg)

The archived revision was `18e14e3b4ae8132f5bc7d5e12243a5240dd8ca04`.
Each local Standard6 station used `bluerov2_cfd`, 0.5 ms physics steps,
a 400 Hz ArduSub JSON feed, MAVSDK, Zenoh, IMU, Bar30, DVL, Ping360
and the Viser server. Measurements exclude browser rendering. Each mode
ran three times for 600 s after 5 s warmup. The scripts launched one
station at a time. Each long run includes the control exercise followed
by a long steady period. The separate 60 s runs maintain changing inputs.

| Mode | P50 / P95 / P99 (ms) | P99.9 (ms) | Over 0.5 ms | Finished late | Mean CPU | Peak RSS (MiB) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Native CPU | 0.116 / 0.522 / 0.829 | 1.286 | 5.94% | 11.13% | 48.2% | 502 |
| Newton CPU | 0.201 / 0.624 / 0.927 | 1.384 | 12.10% | 21.39% | 66.3% | 881 |
| CUDA Graph | 0.380 / 0.779 / 1.031 | 1.508 | 25.69% | 68.37% | 100.2% | 1,046 |

The columns report medians of the three per-run statistics. Process-tree
CPU uses one logical CPU as 100%. All nine trials recorded exactly
1,200,000 completed steps each, RTF 1.000 and zero observed sensor and
clock discontinuities. All passed the eight manual directions, neutral
release, ten motion checks and disarm checks. No run achieved both P99
at most 0.5 ms and a strict over-budget fraction below 1%. The
[station table](ut27-data/follow-up/stations.csv) preserves the earlier
and current cohorts. The raw checks return failure when a target is missed.

The worst Graph completion lag was 38.652 ms. That step started 38.224 ms
after its scheduled start and took 0.928 ms to compute. A chain of 2,531
late steps extended through that peak. Computation alone cannot explain
the accumulated delay. The largest observed single-step computation in
the same run was 3.879 ms. The data do not isolate an OS scheduling cause.

Compared with the earlier archived CPU cohort at `adbd8d4` and Graph
cohort at `3e5b9f4`, all three P99 values increased. Newton CPU P50
fell from 0.265 to 0.201 ms and budget misses from 14.49% to 12.10%.
Native CPU misses rose from 2.76% to 5.94%, and Graph misses rose
from 25.11% to 25.69%. The cohorts were collected at different times.
Changes in host load and runtime revisions preclude attributing each
difference to a specific code change.

[Per-run CPU results](ut27-data/follow-up/cpu-trials.csv) and
[Graph results](ut27-data/follow-up/graph-trials.csv) include SHA-256
trace identifiers, sensor transport, resource samples and peak delay.
Transport starts at publication. The metric excludes earlier queuing,
measurement preparation and any staging delay.

### Where the computation overruns occurred

The [phase table](ut27-data/follow-up/phases.csv) groups all 10.8 million
steps by raw trace index modulo five, counting from zero at the first
recorded step before warmup. At 2 kHz, five steps span one 400 Hz
period. Phases 0 and 1 made up 40% of the steps and accounted for
**99.29% of Native, 96.91% of Newton CPU and 98.51% of Graph overruns**.
Phase 0 alone accounted for 56.37%, 58.04% and 77.82% respectively.
Each run's total agreed with the separately computed timing report.
Several tasks share that cadence. The grouping identifies when to
profile and cannot assign the cost to one task.

### Short trials with changing controls

The [dynamic table](ut27-data/follow-up/dynamic.csv) records a 60 s
wall window per mode and setting. The independent variable was the
station configuration. The control exercise was repeated, and individual
PWM updates depended on feedback and scheduling.

| Configuration | Native P99 (ms) | Newton CPU P99 (ms) | Graph P99 (ms) |
| --- | ---: | ---: | ---: |
| Staged observers, `cc66ebc` | 0.740 | 0.844 | 0.974 |
| Immediate observers, `de0bf69` | 0.837 | 0.964 | 1.001 |
| Immediate with 250 µs spin, `18e14e3` | 0.832 | 0.883 | 0.990 |

The JSON feed to the controller stays on its 400 Hz schedule. With
`UUV_STAGE_OBSERVATIONS=1` the other native sensor outputs are processed
one tick later and Ping360 two ticks later on a regular timeline. The
capture retains the original time and geometry. Staging adds latency
and Graph's fraction over budget rose from 25.19% to 26.12% in this
screen. The immediate Native run completed 119,999 steps, one short
of the rate criterion. `UUV_STEP_SPIN_US=250` raised mean process-tree
CPU from 48.6%, 65.8% and 92.8% to 81.7%, 94.5% and 108.9%
respectively. Both options remain off by default.

For a closer comparison, the last six runs alternated the archived
baseline (`ee8569c`) and current code (`18e14e3`) in pairs on the same
host, with default options. Each pair used the same 60 s control exercise.
Only one run per revision and mode is available.

| Mode | P50 before → after (ms) | P99 before → after (ms) | Over budget before → after | CPU before → after |
| --- | ---: | ---: | ---: | ---: |
| Native CPU | 0.124 → 0.113 | 0.849 → 0.837 | 5.84% → 5.00% | 49.1% → 47.8% |
| Newton CPU | 0.270 → 0.198 | 1.017 → 0.926 | 18.49% → 11.16% | 80.3% → 64.9% |
| CUDA Graph | 0.338 → 0.342 | 1.020 → 1.086 | 25.31% → 25.39% | 93.4% → 94.2% |

Both CPU modes improved on this short comparison. Graph P99 increased,
and its fraction over budget moved by 0.08 percentage points. There
were no observed clock or sensor discontinuities. The older 600 s
cohorts in the chart above have different workloads and revisions.

The enabled optimizations cache constant IMU calibration and noise
terms and reuse a fixed-layout Newton CPU state conversion on supported
versions. The CPU path retains upstream forward kinematics and falls
back for unsupported layouts. The seeded IMU comparison reproduced
1,200 samples exactly. The CPU replay test compared rotating states
and contacts against the upstream conversion.

Direct CUDA without graph replay lost the local controller heartbeat
again. The reported rate was about 210 Hz before loss of communication.
The disarm check timed out with an unknown arm state. This run supplies
no valid maneuver or 600 s timing result. The controller checks stayed
enabled.

## Numerical agreement and throughput

The [inertia implementation](cuda-inertia.md) supports a restricted single-world model.
The [inertia run](ut27-data/follow-up/inertia.csv) used a synthetic
diagonal addition of (0.3, 0.2, 0.4) kg and (0.001, 0.002, 0.001)
kg·m² to the standard profile, with the associated Coriolis load.
This is the bounded case in the live CUDA implementation. Unsupported
coupling and excessive values are rejected. Hold and release reseed
the history. The supported station profile still uses zero added mass.

Each solver used the same cyclic 100 Hz commands, a 5 s warmup and
120,000 recorded 0.5 ms steps without sensor or firmware feedback.
There were no contacts. All prescribed smooth-motion checks passed
at 1, 3, 5, 10 and 60 s. Position RMSE against native MuJoCo over 60 s
was **0.01473 mm for Newton CPU and 0.09794 mm for Graph**. This
measures numerical agreement under common inputs. The fitted depth
errors above use measured pressure as the reference.

The [independent-world runs](ut27-data/follow-up/endpoints.csv)
use the CFD profile and seed 731, with current variation of ±0.1 m/s,
2,000 steps per world and five steps per graph. The comparator advances
the CPU worlds serially. At 32 worlds the largest endpoint errors were
0.01501 mm in position, 6.69 × 10⁻⁷ rad in rotation and 1.97 × 10⁻⁶
rad/s in angular velocity. Rotation uses normalized quaternions with
the sign chosen for the shorter chord. Endpoints do not bound the
intervening trajectory.

| Independent worlds | Serial CPU vehicle steps/s | Graph vehicle steps/s |
| ---: | ---: | ---: |
| 1 | 24,935 | 3,902 |
| 8 | 24,352 | 30,930 |
| 32 | 24,174 | 121,433 |

These are aggregate, unpaced free-water results from one run at each
size. Batch sensors, inter-vehicle contacts and concurrent controllers
were outside this experiment.

The [pinned readback test](ut27-data/follow-up/readback.csv) recorded
59 float32 values (236 bytes) each step using a one-step CUDA graph
and seeded 100 Hz open-loop commands. After 1,000 warmup steps per run
the six 10,000-step records in slot order 1, 2, 2, 1, 1, 2 had identical
SHA-256 values. Two slots improved median throughput from 3,741 to
3,830 steps/s (+2.4%). Median host submit-to-consumption P99 increased
from 0.291 to 0.545 ms. A live controller needs its current observation,
so the two-slot schedule remains offline.

## Geometry and identification

The [repaired collision proxy and mesh audit](foam-repair.md) produced
a closed 424-triangle surface with four parts and no detected
self-intersections. The three snapped volume meshes had 1, 3 and 4
connected hull components and 169, 689 and 2,487 concave cells.
All failed mesh quality. The surface is a simplified collision model.
A measured wetted surface, passage checks, valid meshes and force
convergence are required before adopting any new hull coefficients.

## Readiness by acceptance item

Each of the 36 project criteria appears once below. The earlier report
grouped work by topic and used a different denominator. Verification
covers the tested conditions only. The two long-duration items ask
whether timing was measured. The timing targets failed in both modes.

| Area | Status | Items covered |
| --- | --- | --- |
| CPU (3) | Implemented and verified | Recorded log replay, local ArduSub closed loop, long-duration measurement |
| CPU (7) | Further validation needed | Independent hydrodynamics, per-vehicle configuration, T200, six-axis drag and damping, current and free surface, sensor fidelity, running on a host without a GPU |
| CPU (3) | Experimental | Immersed volume from geometry, moving center of buoyancy, added mass with Coriolis |
| GPU (11) | Implemented and verified | Physical CUDA device, Warp fluid loads, Warp propulsion, Newton/MJWarp integration, resident state with a host mirror, graph replay, CPU SITL link, sensor and communication paths, single-vehicle closed loop, prescribed-input CPU parity, long-duration measurement |
| GPU (1) | Experimental | Multiple independent vehicles with separate commands and currents |
| Platform (7) | Implemented and verified | Device selector, CLI and GUI compatibility, existing tests, new regression tests, publication figures and tables, archived raw evidence and reproduction, feature-branch synchronization |
| Platform (2) | Further validation needed | Shared profile coverage across solvers, automated Real2Sim fit |
| Platform (1) | Experimental | Cross-platform measurements with the [common reduced model](feedback-replay.md) |
| Platform (1) | Technically blocked | New OpenFOAM vehicle coefficients after mesh qualification |

This gives 21 verified, 9 requiring additional validation, 5 experimental
and 1 blocked. The count gives all items equal weight. It cannot measure
physical fidelity or the work left. The synchronization item requires
matching local and remote hashes after publication. The local handoff
records the check separately.

**Missing data.** The CPU tests hide CUDA on an equipped machine.
A host with no NVIDIA hardware or drivers remains untested. The recordings
lack independent synchronized pose and velocity truth, partially submerged
volume and center measurements, and identified vehicle inertia and drag
across the operating envelope. A separate trial set is needed to evaluate
the refit without reusing recordings.

**Unimplemented scope.** Firmware-level timestamps spanning the whole
feedback path, per-world closed loops with the complete sensor suite
and a comparison of equivalently configured native underwater models
in each external simulator remain open. The next timing experiment
should separate controller exchange from observation costs at fixed
capture times. Keep current sensor integrity and disarm checks enabled.

## Reproduction

Raw data, exact launch scripts and logs are under
`/home/khm/UUV-SIM/stage6-ee8569c` outside the repository. See
`PLAN.md` and `HANDOFF.md` there. The environment is the same as in
the [previous study](ut27-gpu.md#evidence-and-reproduction). Use the
project environment with the local SITL firmware and no physical
vehicle. Run one benchmark at a time and use a new output directory.

The calibration used the runtime at `87b67e7` with the calibration tools
preserved at `c3cc6b9`. The script below extracts the combined revision
for calibration. The offline CUDA and world runs used `18e14e3`.
The later report tools do not change that runtime.

```bash
set -eu
cd /home/khm/UUV-SIM/main
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export ARDUPILOT_ROOT=/home/khm/robotics/underwater/ROS2-mujoco-UUVsimulator/ardupilot
base=/home/khm/UUV-SIM
out=$(mktemp -d "$base/repeat-follow-up-XXXXXXXX")
bags=$base/stage2-ff51c74/calibration/run2/bags
p=$PWD/.venv/bin/python
mkdir "$out/calibration"
git archive c3cc6b9 | tar -xf - -C "$out/calibration"
(
    cd "$out/calibration"
    "$p" -m tools.refit_heave search "$bags" "$out/refit" --workers 8
    "$p" -m tools.refit_heave confirm "$bags" "$out/refit" --engine newton-mujoco
)
"$p" -m tools.refit_report "$bags" "$out/refit" "$out/motion"
"$p" -m tools.readback_ablation "$out/readback1"
bash tools/run_inertia_worlds.sh "$out/ext1"
```

Use a clean archive for each station. Run the commands in the same
shell as above. The control exercise selects the same mode order
within each trial group. The matched pair reverses Newton CPU order.

```bash
export UUV_STAGE_OBSERVATIONS=0 UUV_STEP_SPIN_US=0 STATION_DYNAMIC=1
station() {
    local mode=$2 engine=$2
    export STATION_DEVICE=cpu STATION_GRAPH=0
    if [[ $mode == graph ]]; then
        engine=newton-mujoco
        export STATION_DEVICE=cuda STATION_GRAPH=1
    fi
    bash tools/qualify_station.sh "$out/$1/$mode-1" "$engine" 60 bluerov2_cfd
}
for series in dynamic1 dynamic2 dynamic3; do
    mkdir "$out/$series"
    case $series in
        dynamic1) export REV=cc66ebc UUV_STAGE_OBSERVATIONS=1 ;;
        dynamic2) export REV=de0bf69 UUV_STAGE_OBSERVATIONS=0 ;;
        dynamic3) export REV=18e14e3 UUV_STEP_SPIN_US=250 ;;
    esac
    for mode in mujoco newton-mujoco graph; do station "$series" "$mode"; done
done
REV=$(git rev-parse 18e14e3)
export UUV_STEP_SPIN_US=0 STATION_DYNAMIC=0 REV
for group in cpu1 gpu1; do
    mkdir "$out/$group"
    echo "$REV" > "$out/$group/revision.txt"
    if [[ $group == cpu1 ]]; then
        export STATION_DEVICE=cpu STATION_GRAPH=0
        runs=(newton-mujoco-1 mujoco-1 mujoco-2 newton-mujoco-2 newton-mujoco-3 mujoco-3)
    else
        export STATION_DEVICE=cuda STATION_GRAPH=1
        runs=(newton-mujoco-1 newton-mujoco-2 newton-mujoco-3)
    fi
    for run in "${runs[@]}"; do
        bash tools/qualify_station.sh "$out/$group/$run" "${run%-*}" 600 bluerov2_cfd
    done
    "$p" -m tools.station_trial_report "$out/$group" "$out/$group/report" --device "$STATION_DEVICE"
done
mkdir "$out/before" "$out/after"
export STATION_DYNAMIC=1
for pair in before:mujoco after:mujoco after:newton-mujoco before:newton-mujoco before:graph after:graph; do
    export REV=18e14e3
    if [[ $pair == before:* ]]; then export REV=ee8569c; fi
    station "${pair%:*}" "${pair#*:}"
done
"$p" -m tools.followup_report "$base/stage3-cpu-b9e6db6/qualify/paired1" "$base/stage4-gpu/graph1" \
    "$out/cpu1" "$out/gpu1" "$out/ext1" "$out/readback1" "$out/tables" \
    --dynamic "$out/"{dynamic1,dynamic2,dynamic3,before,after}
```

Add `--require-targets` to each station report command to exit nonzero
when a timing or delivery threshold fails. Save each report into a fresh
directory. To reproduce the failed direct-mode test separately, run
`REV=18e14e3 STATION_DEVICE=cuda STATION_GRAPH=0 STATION_DYNAMIC=1 bash tools/qualify_station.sh "$out/direct1" newton-mujoco 60 bluerov2_cfd`.
The [mesh procedure](foam-repair.md) is independent of the station.
