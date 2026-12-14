# UT27 CPU and CUDA results

Paper 2041 · 14 December 2026 · Ryzen 9 9950X3D · RTX 5080 · Ubuntu 24.04

This report describes the original revisions. The
[follow-up measurements](ut27-follow-up.md) update the motion fit,
station timing, CUDA inertia, transfer experiments and geometry checks.

**Native MuJoCo consumed the least CPU and memory in the single-vehicle
station. CUDA Graph sustained a working controller loop and enabled high
aggregate throughput in independent worlds. Every station configuration
missed the step computation target.** The [CPU baseline](ut27-cpu.md),
[model equations and parameters](ut27-model.md) and
[prior work](ut27-evidence.md) define the scope of these results.

![CPU and GPU data flow](ut27-data/architecture.svg)

Use `make viser DEVICE=cpu` for the default Newton CPU station,
`make viser DEVICE=cpu ARGS="--engine mujoco"` for native CPU, or
`make viser DEVICE=cuda` for the experimental CUDA Graph station. Set
`ARDUPILOT_ROOT` to the installed local ArduPilot source first. Stop the
station before changing device. CUDA initialization fails explicitly when
no CUDA device is visible. The direct CUDA option `GRAPH=0` is for diagnostic
work. It lost the controller connection in every motion trial on this host.

![Actual CUDA station with the software WebGL browser used for a separate functional check](ut27-data/viser-cuda.png)

## A. Single-vehicle physics

The recorded loop ran a 10 s cyclic six-channel PWM command at 100 Hz with
a 0.5 ms physics step. One independent invocation per mode used the same
command hash, 14.8 V, initial state, CFD profile and scene. After the first
1,000 steps, 19,000 steps contributed to each timing distribution. The loop
includes trace capture, command insertion and the live-style 188-byte CUDA
readback. Step percentiles cover the physics call. There was no pacing,
flight controller, sensor publication or renderer. [CSV](ut27-data/gpu/physics.csv)
and [JSON](ut27-data/gpu/physics.json) give complete observations.

| Execution | Loop steps/s | P99 ms | Above 0.5 ms | Setup s | First 0.5 sim s, wall s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Native CPU | 13,633 | 0.126 | 0.016% | 0.163 | 0.075 |
| Newton CPU | 4,663 | 0.337 | 0.237% | 3.437 | 0.219 |
| Newton CUDA direct | 216 | 6.437 | 100% | 3.520 | 5.282 |
| Newton CUDA Graph | 3,314 | 0.377 | 0.032% | 3.559 | 0.903 |

![Identical PWM replay costs](ut27-data/gpu/physics.svg)

At this observation boundary graph replay increased the recorded CUDA
loop rate by 15.36×. The direct run spent most of its time dispatching work.
Its smaller explicit stream wait cannot be interpreted as lower GPU cost.
Every CUDA physics call waited for the readback before returning. The
measured setup and first 0.5 s include import, model creation and first-use
work in their respective intervals. The local Warp cache was warm. No
isolated cold-compiler cost was measured. Each rate is a single observation.

## B. Controller-in-the-loop station

The CPU revision was `adbd8d4a1ae4c6997b3c9049540d141805b6a37d`. The CUDA
revision was `3e5b9f43f7da9fa34486be68260d2f09bcb8cb0f`. The two series
ran sequentially from Git archives on this machine. Both used the Standard6
research pool, `bluerov2_cfd`, 0.5 ms physics, 100 Hz motors, the 400 Hz
simulation-time ArduSub JSON feed, local MAVSDK, Zenoh, four sensors and the
Viser server. Browser rendering was excluded. The separate browser check
above lasted 85 s and used software WebGL.

Each timing interval covers 600 wall seconds after a 5 s warmup. The control
test exercised eight signed stick directions, neutral releases, ten automatic
maneuvers and disarm, then idled. Its telemetry observation lasted at least
610 s. Sequence checks cover that observation, which has a different start
from the step trace. Values below are medians of three per-run statistics.
CPU usage counts one logical CPU as 100%. RSS is sampled process-tree RSS.

| Execution | P50 / P95 / P99 / P99.9 ms | Over 0.5 ms | Late finishes | Mean CPU | Peak RSS MiB | Control result |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| Native CPU | 0.103 / 0.459 / 0.670 / 1.054 | 2.761% | 6.837% | 43.26% | 501.5 | 3/3 |
| Newton CPU | 0.265 / 0.626 / 0.814 / 1.234 | 14.494% | 31.781% | 75.14% | 880.6 | 3/3 |
| Newton CUDA Graph | 0.371 / 0.655 / 0.792 / 1.204 | 25.115% | 51.982% | 93.42% | 1,045.8 | 3/3 |
| Newton CUDA direct | unavailable | unavailable | unavailable | unavailable | unavailable | 0/3 |

All nine completed motion runs finished disarmed, with zero observed
clock, IMU, pressure, DVL or Ping360 discontinuities. Each CPU window and
the first two Graph windows contained 1,200,000 steps. The third Graph
window contained 1,199,999 steps, 1,999.99833 Hz and RTF 0.99999917.
It failed the strict 2,000 Hz rate test. **Every completed window failed
both P99 ≤ 0.5 ms and less than 1% over budget.** The worst scheduled
completion delays were 3.699, 6.911 and 5.601 ms respectively. A step can
finish late even when its own work fits within budget.

[CPU trials](ut27-data/cpu-station.json) · [Graph trials](ut27-data/gpu/graph-station.json)
· [Combined trials](ut27-data/paired/station-plots.csv) · [Numerical and timing criteria](ut27-data/numeric-gates.json)

![Computation distribution](ut27-data/paired/compute.svg)
![Computation and completion misses](ut27-data/paired/deadlines.svg)
![Resource accounting](ut27-data/paired/resources.svg)
![Worst scheduled finish](ut27-data/paired/worst-lateness.svg)

A separate [continuous input test](ut27-data/gpu/dynamic.csv) aligned the
timing window with 60 s of changing input. Native CPU, Newton CPU and Graph
completed 120,000 steps each, with 469, 454 and 453 panel PWM changes.
P99 was 0.635, 0.835 and 0.742 ms. The corresponding over-budget fractions
were 2.405%, 13.699% and 25.028%. All ended disarmed without observed gaps.
These are individual trials. Panel changes are sampled observations.

### Controller, sensor and transfer costs

The medians of per-run median stick-to-panel response were 103.10, 102.73
and 102.44 ms for native, Newton CPU and Graph. This includes telemetry
and display sampling. A packet-level trace across FCU receipt, PWM,
device execution, sensing and return to firmware is still missing. The
corresponding launch-to-health medians were 3, 8 and 9 s, with second
resolution. On Graph the median Zenoh publication-to-callback P99 was
0.175 ms for IMU, 0.176 ms for Bar30, 0.204 ms for DVL and 0.112 ms
for Ping360. Modeled capture delay is separate.

Each live CUDA step copied 236 bytes into pinned host memory, or 472 kB/s
at 2 kHz. Each motor update uploaded 32 bytes, or 3.2 kB/s at 100 Hz.
These are the explicit command and mirror payloads. Hold and release
reseeding, solver-internal operations and driver traffic are outside these
counts. The logged 1,240,000-step prefixes include startup and idle time.
Their median host wait was 279.16 µs per step. It includes outstanding
device work, not just memory transport. Two alternating one-step graphs
retain the ordering of command and measurement events. There is no claim
of overlap between successive host observations. Median peak compute VRAM
was 390 MiB. Mean whole-board utilization sampled every 3 s over each
process lifetime had a median of 56.74%. The board includes desktop work.

### Direct CUDA connection failure

All three normal station attempts failed while waiting for manual control.
The panel showed a disconnected link, unknown armed state and pending
disarm. The managed loopback processes were stopped. No complete motion
report or 600 s motion interval exists for direct CUDA. The recent-attitude
check also timed out. The freshness rules remained unchanged.

A [different, command-free observer](observe-station.md) then recorded
three 600 s windows on the same direct CUDA solver and local firmware.
[Raw summaries](ut27-data/gpu/passive.json) report 224.035, 202.327 and
209.147 Hz. The median RTF was 0.10457, P99 6.890 ms, and all observed
steps exceeded budget. The panel was observed online for a median 28.79%
of each window. Its startup connection retries and unknown states are
retained. The median heartbeat expiration count was 59. The nominal
100 Hz clock arrived at about 10.46 Hz in wall time. Consecutive sequence
numbers therefore give a misleading impression if cadence is omitted.
The catch-up policy can reset scheduled deadlines. The original continuous
2 kHz timeline accumulated about 542 s of lag by the end of the median
run, including startup. These three observations never enter the motion
table as completed qualifications.

## Numerical agreement and measured motion

On the 60 s PWM cycle the Graph versus native vector RMS differences were
0.1081 mm in position, 0.1017 mm in depth, 0.0659 mrad in orientation,
3.77 µm/s in velocity and 0.875 µrad/s in angular rate. The free-hull
kinetic energy RMS difference was 0.766 µJ. External load differences were
15.2 µN and 9.74 µN·m. The external wrench excludes actuator site forces,
which are recorded separately, and solver contact reactions. The comparison
includes the effects of float32 Newton/Warp state and different integration
paths. It does not isolate rounding error from all solver effects.

![Cumulative errors at the five locked horizons](ut27-data/gpu/parity.svg)

The [trajectory table](ut27-data/gpu/parity.csv) includes Newton CPU,
rest, decay, partial submergence, entry and floor contact. All applicable
smooth gates passed at 1, 3, 5, 10 and 60 s where available. At the floor
both native and Graph registered the same 31 contact ticks with 0.152 mm
position RMSE over 3 s. The entry and partial cases had 0.000913 and
0.00961 mm position RMSE. Those event cases have no smooth pass label.
They do not validate water impact or the physical contact model.

Ten [hull wrench checks](ut27-data/gpu/hull.json) and the
[864-pose displacement sweep](ut27-data/gpu/displacement.json)
passed. Maximum absolute wet-fraction error was 2.98 × 10⁻⁸ and the
maximum centroid component error was 3.30 µm. The sealed-volume geometry
is approximate. The main CFD trajectory uses the default waterline model.
Device T200 tests exercise voltage interpolation, reversal, partial
immersion, optional inflow, reaction torque, invalid voltage and dynamic
graph commands. The rotor time constants remain priors.

### DFKI replay

The [recorded motion](ut27-data/dfki/motion.csv) uses measured PWM and voltage
from the random training recording and the previously used 7m regression
recording. The [source hashes and residual checks](ut27-data/dfki/report.json)
refer to the standard DFKI scene and profile, separate from the CFD station.
Each 10 s window used modeled sensor capture times, a 0.5 s timing exclusion
and no live FCU. The [rate sweep](ut27-data/gpu/rate-sweep.csv) contains 12
CPU windows, six Graph windows and two 2 kHz direct CUDA windows at four
error horizons. Timing fractions there use the period at each tested rate.

| Recording and mode | Relative depth RMSE at 1 / 3 / 5 / 10 s, m | 10 s roll / pitch / yaw rate RMSE, rad/s |
| --- | --- | --- |
| random, Newton CPU | 0.00424 / 0.00521 / 0.04262 / 0.05660 | 0.1595 / 0.1296 / 0.1845 |
| random, CUDA Graph | 0.00424 / 0.00521 / 0.04262 / 0.05664 | 0.1595 / 0.1296 / 0.1845 |
| 7m, both Newton paths | 0.01705 / 0.05634 / 0.08029 / 0.31273 | 0.2738 / 0.2823 / 0.2794 |

![Recorded and replayed relative depth and angular rates. The two solver lines substantially overlap.](ut27-data/dfki/motion.svg)

The direct and Graph pressure and angular-rate residual arrays agreed
exactly at the sampled times. The Newton 7m depth RMSE at 10 s was 0.31336,
0.31317 and 0.31273 m at 500, 1,000 and 2,000 Hz. Changing the timestep
alone did little to address the observed physical error. No full trajectory
ground truth in six degrees of freedom or independent new recording was
available. Do not pool these two windows with the separate multi-run
[calibration study](real2sim-score.md).

## C. Independent worlds

The [batch study](vehicle-worlds.md) used one Standard6 body per world,
a 0.5 ms step, two warmup steps, independent seeded commands at 100 Hz
and 2,000 timed steps per world. A CUDA event spans the stream interval.
Wall time includes host graph dispatch and completion. The final CSV is
read after the timer. No controller, sensor pipeline, policy readback,
shared water or wake interaction runs in this mode. Each size and dispatch
variant was timed once. [CSV](ut27-data/gpu/worlds.csv) and
[JSON](ut27-data/gpu/worlds.json) include all 19 configurations.

![Device-resident throughput](ut27-data/gpu/worlds.svg)

| Worlds | Aggregate vehicle steps/s | Per-world steps/s | Warp pool high MiB | Peak board MiB |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 3,867 | 3,867 | 46.6 | 510 |
| 32 | 120,389 | 3,762 | 56.3 | 510 |
| 2,048 | 5,213,453 | 2,546 | 707.5 | 1,150 |
| 4,096 | 7,791,325 | 1,902 | 1,369.1 | 1,822 |
| 16,384 | 11,004,219 | 672 | 5,338.6 | 5,790 |
| 32,768 | 10,648,167 | 325 | 10,631.4 | 11,102 |

The largest tested batch was 32,768. The largest tested batch above
2,000 steps/s per world was 2,048. Neither observation establishes a
memory ceiling. Peak board memory includes desktop and setup work, sampled
every 0.5 s. The Warp allocator value excludes non-pool allocations.
Large batches share setup and resident work, so these figures do not
predict the speed of multiple complete stations.

At 32 worlds the direct and 1/2/5-step Graph rates were 8,349, 120,389,
121,015 and 121,384 vehicle steps/s. The final exported states matched
byte for byte at one world. At 32 worlds the largest absolute differences
from the one-step graph were 9 × 10⁻⁹ m and 1.08 × 10⁻⁸ m/s per exported
component. Input, seed and tick counts matched. The separate 101-step
CLI check used 32 worlds, five-step graphs, a 0.05 m/s per-axis current
spread and a reset of world 3 before step 37. Its final counter was 64
while the others reached 101. Selective reset is supported for nonzero
worlds in the tested free-water case. Contact-state isolation is unverified.

The [serial CPU comparison](vehicle-worlds-cpu.md) reused the command
kernel and seeds at 1, 8 and 32 worlds. The [endpoint table](ut27-data/gpu/cpu-worlds.csv)
gives maximum position error 15.98 µm, COM velocity error 1.02 µm/s,
RPM difference 0.000108 and thrust difference 3.06 × 10⁻⁷ N at 32 worlds.
GPU endpoint CSVs omit orientation and angular rate. CPU command generation
was outside the timer. GPU command generation was inside. The CPU total
of 24,792 steps/s at 32 serial worlds therefore has a different cost scope.

## External engines

Three [common underwater feedback replays](feedback-replay.md) per
engine used the same six T200 force traces, submerged mass, diagonal
inertia, CoB lever and water-relative damping. Each backend evaluated
loads on its own state at 0.5 ms for one second, starting from rest.
This extends the [frozen applied-wrench study](wrench-replay.md).
There was no physics warmup subtraction for these 2,000 steps.

| Engine | COM RMS difference, µm | Attitude RMS difference, µrad | Median loop s |
| --- | ---: | ---: | ---: |
| MuJoCo reference | 0 | 0 | 0.04562 |
| Stonefish | 1.403 | 11.70 | 0.00131 |
| Gazebo Sim 8 | 1.283 | 11.88 | 1.92598 |
| Isaac Sim 6.0.1 CPU PhysX | 1.238 | 10.01 | 1.36373 |

![Free-water feedback differences](ut27-data/gpu/feedback.svg)

The [three-repeat differences](ut27-data/gpu/feedback.csv) measure
integration and coupling consistency. Each implementation uses its own
language bindings and observation path, including C++ in Stonefish and
per-step Python tensor access in Isaac. The [process measurements](ut27-data/gpu/platform-scope.csv)
also cover schedule preparation for MuJoCo, compilation for Stonefish
or the Docker client for Gazebo. **Gazebo command resource statistics
belong to the Docker client.** Three [in-container checks](ut27-data/gpu/additional-platform-checks.csv)
produced the same three state traces with a median simulator-process CPU
of 4.73% during the loop and a median peak RSS of 99.87 MiB. They still
exclude the rest of the container. These scopes do not support a platform
efficiency ranking.

Three more Isaac runs rendered the rigid cube at 640 × 480 with a 20 Hz
offscreen camera. Each returned 20 distinct RGB hashes without advancing
the physics during capture. The three state files matched the corresponding
no-camera runs byte for byte. The application remained headless in both
conditions. Median command wall time was 6.31 s without the camera and
6.80 s with it. Median maximum process RSS was 5,984 and 6,073 MiB.
The corresponding whole-board sampled peaks were 1,927 and 2,106 MiB.
The camera loop times were 2.387, 1.360 and 1.318 s after renderer warmup.
That spread precludes an inference of negligible rendering cost.

The cube contains no BlueROV2 visual assets. The experiment excludes native
platform hydrodynamics, contacts, surface crossings, the sensor suite and
flight controller. There is no like-for-like Isaac versus UUV-SIM full
controller cost or measured platform-native accuracy comparison. The
separate OceanSim Kit installation did not supply any of these results.

## Completion assessment

The status applies only to the workload and evidence named in each row.

| Area | Status | Evidence or missing condition |
| --- | --- | --- |
| CPU physics and vehicle configuration | Implemented, further validation needed | Shared runtime, vehicle profiles and a synthetic two-thruster import. A second independently measured vehicle has not been qualified. |
| T200 actuation | Implemented, further validation needed | Voltage tables, dynamic response, reversal and low-speed cases. Rotor response, inflow, cavitation and ventilation need measured coefficients or additional models. |
| Immersion and dynamic CoB | Experimental | Sealed solids, analytic checks, restoring moments and CUDA agreement. Actual displacement, flooding and water impact are unmeasured. |
| Six-axis damping and current | Implemented, further validation needed | Dissipation checks and profile replays. Signed translation fit is experimental. Rotation remains prior-driven. |
| Added inertia and Coriolis | Experimental | Synthetic CPU and isolated Warp matrix tests. Physical coefficients unavailable. The live CUDA path rejects nonzero added mass. |
| Environment and sensors | Implemented, further validation needed | CPU environment options, mounted kinematics, telemetry and delay checks. Sensor fidelity needs synchronized external truth. |
| CPU without visible CUDA | Implemented and verified | Both CPU paths ran with CUDA hidden. A separate computer without NVIDIA hardware or drivers was unavailable. |
| CPU and Graph SITL integration | Implemented and verified | Nine completed local motion and disarm runs. Runtime device and solver checked at startup. |
| 0.5 ms station computation budget | Technically blocked on this configuration | All complete runs failed both computation tests. The live path still synchronizes and publishes on the physics timeline. |
| CUDA resident loads and rigid integration | Implemented and verified | Actual RTX 5080, Standard6, supported CFD profile, alternating graph replay, host mirror and prescribed-input parity. |
| Direct CUDA controller motion | Technically blocked | Heartbeat expiry on all three attempts. Three passive trials measure the failure mode. |
| Independent worlds | Experimental | Up to 32,768 tested. Selected-world reset and reproducible commands in free water. No batch sensor suite. |
| Measured PWM replay and calibration | Implemented, further validation needed | Reused DFKI sources, training-only multi-horizon scoring and fixed cost gates. No independent holdout claim. |
| Vehicle-specific CFD and identification | Insufficient measured data | The [surface audit](foam-surface.md) failed. The [sphere method](forced-sphere.md) is synthetic. No new grid-converged hull coefficients. |
| Platform-native underwater comparison | Not implemented | Different native rigs and input mappings remain unmatched. Only the common reduced model was run. |
| Asynchronous transfer ablation and full packet timing | Not implemented | Pinned buffers are active. No double-buffer overlap experiment or end-to-end timestamp trace across firmware. |
| Integrated interface and regression | Implemented and verified | CPU default, explicit device selection, Viser and CLI smokes, project and Jazzy suites, API checks. |

The [training ablations](feature-costs.md) cover motor lag, inflow,
rotation, sealed geometry, calibration and the registered translation prior.
The [accuracy-cost frontier](calibration-frontier.md) is tied to its own
recordings and timing scope. The [CPU optimization record](ut27-cpu.md)
and the matched CUDA Graph experiment above supply implementation and
dispatch comparisons. Further one-factor trials for measured added
mass, Coriolis, independent CoB shifts, directional forces and transfer
overlap remain open. Fully submerged DFKI windows cannot identify partial
immersion. No priority claim follows from the results.

## Evidence and reproduction

The runtime was frozen before the comparisons. The additional analysis
tools and observer are in `a3b533a6aa26d944cbe1219e634a0b548120cd05`.
The offline studies used the runtime checkout at `3e5b9f4` while tools
and documentation were being developed. Detailed local records retain
working-tree status where available. The long stations used clean archives.
The initial CPU DFKI file predates device metadata, so the plots verify
source, profile and scene hashes without asserting identical runtime builds.

The environment used Python 3.12.3, MuJoCo 4.1.0, Newton 1.9.0,
mujoco-warp 4.1.0 and Warp 1.20.1 in the project environment. Isaac used
its installed isolated environment. Raw traces, logs, profiles, compiler
output and checksums are kept outside Git under `/home/khm/UUV-SIM/`
in `stage3-cpu-b9e6db6`, `stage4-gpu` and `stage5-comparison`.
Use fresh output directories. Run each cohort serially without other
heavy workloads. Keep the [CPU reproduction](ut27-cpu.md#reproduction)
on its recorded revision. Use the current checkout for the commands below.

```bash
cd /home/khm/UUV-SIM/main
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export ARDUPILOT_ROOT=/home/khm/robotics/underwater/ROS2-mujoco-UUVsimulator/ardupilot
out=$(mktemp -d /home/khm/UUV-SIM/repeat-XXXXXXXX)
p=.venv/bin/python
export REV=3e5b9f43f7da9fa34486be68260d2f09bcb8cb0f
mkdir "$out/graph1"
echo "$REV" > "$out/graph1/revision.txt"
for i in 1 2 3; do
    STATION_DEVICE=cuda STATION_GRAPH=1 bash tools/qualify_station.sh "$out/graph1/newton-mujoco-$i" newton-mujoco 600 bluerov2_cfd
done
"$p" -m tools.station_trial_report "$out/graph1" "$out/graph1/report" --device cuda --cuda-graph
STATION_DEVICE=cuda STATION_GRAPH=1 STATION_DYNAMIC=1 bash tools/qualify_station.sh "$out/dynamic" newton-mujoco 60 bluerov2_cfd
for i in 1 2 3; do
    bash tools/observe_station.sh "$out/plain-observation-$i" 600
done
for group in components parity-final physics worlds external; do
    MAX_WORLDS=512 bash tools/run_ut27_cohort.sh "$out" "$group"
done
"$p" -m tools.ut27_results "$out" "$out/tables"
```

The strict station gate uses `--require-targets` with a new report
directory and exits nonzero on the measured data. For a direct-mode
motion attempt use `STATION_GRAPH=0` with the same station command and a
fresh destination. A failed attempt may end before a full timing file
exists. The observer is documented [separately](observe-station.md).
Set `MAX_WORLDS=32768` to include the larger scale points if the host has
sufficient memory. The [CPU batch procedure](vehicle-worlds-cpu.md)
explains the different timing scope. The optional `--station` and
`--resources` report flags expect the additional board and render logs
of the archived study. The default comparison needs neither.

```bash
bags=/home/khm/UUV-SIM/stage2-ff51c74/calibration/run2/bags
"$p" tools/rate_replay.py "$bags" "$out/cpu-rates"
"$p" tools/rate_replay.py "$bags" "$out/cuda-rates" --device cuda
"$p" tools/rate_replay.py "$bags" "$out/direct-rates" --device cuda --no-cuda-graph --rate 2000
"$p" -m tools.plot_rate_replay --cpu "$out/cpu-rates" --cuda "$out/cuda-rates" --bags "$bags" --output "$out/dfki"
make test
make test-jazzy
make docs-check
```

See the [station plot procedure](station-plots.md) for grouping multiple
revisions under one workload and the [external protocol](feedback-replay.md)
for offscreen captures. The earlier [CFD grid and drag record](ut27-stage2.md#cfd-evidence-and-limits)
contains the inherited coefficient study. No original bags, binary traces
or large mesh fields are embedded in this report.
