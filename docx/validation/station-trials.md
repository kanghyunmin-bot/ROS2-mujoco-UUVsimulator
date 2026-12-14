# Local ArduSub station trials

The archived station revision was `2dd357ba5ba7848fd3d80373e8d8972fa4b6f204`.
Each run used its own checkout, a local ArduSub SITL process, the same
six-motor BlueROV2 Standard scene and the `bluerov2_cfd` hydrodynamic profile,
native Zenoh, sensors and the Viser server. Inputs were driven over the
Viser control WebSocket. There was no measured browser renderer. The
sequence was Newton, native, native, Newton, Newton, native. These were
distinct launches on the same host. This is a functional maneuver and
long-duration station test. Manual and automatic maneuvers occupy only
part of each run. The controller remained disarmed after the checks.

![Computation and completion statistics](station-timing.svg)

The fixed measurement interval is 600 wall seconds after 5 seconds of warmup.
All percentiles below are medians of the three per-trial statistics per engine.
Each late step completed after its scheduled start plus 0.5 ms. Each over-budget
step took more than 0.5 ms to compute. Sleep, catch-up and carry-over lateness
can make the two percentages differ. Each trial includes tracing overhead.

| Engine | Hz | RTF | P50 / P95 / P99 (ms) | Over budget | Finished late | Worst lateness across runs (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Newton CPU | 2000.000 | 1.000000 | 0.3318 / 0.8165 / 1.0647 | 21.289% | 43.749% | 126.454 |
| Native MuJoCo | 2000.000 | 1.000000 | 0.0946 / 0.5535 / 0.8122 | 5.783% | 7.585% | 2.742 |

Across all runs the fixed windows contain 7,200,000 completed steps.
6/6 reached a mean of at least 2,000 Hz and RTF in [0.99, 1.01].
0/6 met both computation requirements (P99 ≤ 0.5 ms and strictly less than 1% over 0.5 ms).
Average rate alone cannot establish deadline compliance.

### Worst observed completion per run

Each row refers to the step with the largest completion delay in one fixed
window. The offset is its actual start minus its scheduled start. The last
column counts consecutive late completions up to and including the peak,
bounded by the start of the window. One long delay can include accumulated
backlog. These timestamps alone cannot identify the underlying OS or code cause.

| Run | Time into window (s) | Start offset (ms) | Step computation (ms) | Completion delay (ms) | Late streak |
| --- | ---: | ---: | ---: | ---: | ---: |
| newton-mujoco-1 | 427.929 | 12.856 | 1.435 | 13.790 | 101 |
| newton-mujoco-2 | 353.813 | 32.018 | 0.590 | 32.108 | 762 |
| newton-mujoco-3 | 298.597 | 126.307 | 0.648 | 126.454 | 1,307 |
| mujoco-1 | 56.503 | 0.016 | 2.924 | 2.440 | 1 |
| mujoco-2 | 176.245 | 0.047 | 3.195 | 2.742 | 4 |
| mujoco-3 | 149.403 | 0.054 | 3.044 | 2.599 | 1 |

### Phase timing

The station prints mean milliseconds per physics step for each phase over
approximately five seconds, rounded to 0.01 ms. These medians use all printed
windows, including startup and shutdown periods outside the fixed trace.
Each entry is the median of the three trial medians. Solver timing includes
state adaptation, guard checks and transform updates. Publication includes
the SITL feed and scheduled sensors. These means cannot explain individual
tail events. Motor updates occur at a lower rate. The separate actuator
study reports their cost per update.

| Engine | Total (ms) | Solver path (ms) | Hull loads (ms) | Publication (ms) |
| --- | ---: | ---: | ---: | ---: |
| Newton CPU | 0.40 | 0.24 | 0.05 | 0.08 |
| Native MuJoCo | 0.17 | 0.02 | 0.04 | 0.08 |

### Process and transport observations

| Engine | CPU (%) | Peak tree RSS (MiB) | Peak compute VRAM (MiB) | Launch to health (s) | Panel change (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Newton CPU | 88.7 | 881.5 | 0 | 9 | 103.1 |
| Native MuJoCo | 42.0 | 502.9 | 0 | 3 | 103.3 |

CPU measures process-tree CPU seconds divided by wall seconds (one logical
CPU is 100%). Use the median of time-weighted means over samples wholly inside
the window. Observed coverage was at least 598.6 seconds per trial.
The table uses the median of per-trial peaks. Tree RSS may count shared pages
more than once. Compute VRAM is sampled every fifth observation with
nvidia-smi. It excludes graphics-only allocations. Zero means no matching
allocation was observed. GPU utilization is unavailable. Launch to health
uses timestamps at one-second resolution and the HTTP server health endpoint.
It is not time to FCU readiness.

All trials passed ten scripted motions and eight manual directions, returned
all six PWM values to neutral on release and ended disarmed. The panel metric
is a median of trial medians, from sending the stick input to the first visible
PWM change in sampled panel data (48/48 observed).
It includes telemetry and UI sampling. It does not estimate actuator lag.

The separately observed clock stream covered at least 610.00 s per run,
with 0 sequence gaps in 366,022 messages. The sensor subscriber
also records startup and control checks. Its sample window differs from both
the clock interval and the 600 s trace. Counts are sums across the six runs.

| Sensor | Received | Sequence discontinuities | Median modeled delay (ms) |
| --- | ---: | ---: | ---: |
| IMU | 185,299 | 0 | 2.498 |
| Bar30 | 37,060 | 0 | 13.036 |
| DVL | 37,060 | 0 | 6.006 |
| Ping360 | 369,527 | 0 | Unavailable |

Modeled delay is the difference between capture and simulated arrival
timestamps, summarized as a median of trial medians. Ping360 lacks that
timestamp pair. No wall-clock network transport latency is inferred.

The [per-run CSV](station-trials.csv) and [audited JSON](station-trials.json)
include SHA-256 digests of the binary step traces. Full evidence is under
`/home/khm/UUV-SIM/stage2-ff51c74/qualify/paired1`. Each trial retains
`steps.bin`, `timing.json`, `station.json`, `resources.jsonl`, the applied
revision, the motion report and the station logs.

### Reproduce the run order

Run on an idle machine from the existing simulator environment with
ARDUPILOT_ROOT set. The report tool is newer than the archived station.
Run the commands below from a checkout containing both revisions. Each
trial must start with free local ports and a fresh destination. The
strict report writes the measured CSV and JSON before exiting unsuccessfully
if any trial misses the targets.

```bash
set -eu
export REV=2dd357ba5ba7848fd3d80373e8d8972fa4b6f204
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
q=$(mktemp -d)
printf '%s\n' "$REV" > "$q/revision.txt"
for run in newton-mujoco-1 mujoco-1 mujoco-2 newton-mujoco-2 newton-mujoco-3 mujoco-3; do
  bash tools/qualify_station.sh "$q/$run" "${run%-*}" 600 bluerov2_cfd > "$q/$run.log" 2>&1
done
.venv/bin/python -m tools.station_trial_report "$q" "$q/report" --require-targets
```
