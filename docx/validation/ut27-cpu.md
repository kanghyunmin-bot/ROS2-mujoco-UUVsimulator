# UT27 CPU qualification, 14 December 2026

The measured build was `adbd8d4a1ae4c6997b3c9049540d141805b6a37d`.
Six 600 s observations after a 5 s warmup were taken sequentially on the
Ryzen 9 9950X3D workstation. Each ran the CFD profile at 0.5 ms with 100 Hz
motors, a 400 Hz ArduSub JSON feed, MAVSDK, Zenoh sensors and Viser serving
the scene. No browser GPU rendering cost was measured. The station activated
eight signed stick directions and ten maneuvers, then idled. All six passed
the motion, neutral and disarm checks. No observed clock or sensor sequence
gaps occurred. Each interval contained 1,200,000 completed steps, RTF 1.
The computation gate **failed on both engines in every run**.

| Engine | P50 ms | P99 ms | Above 0.5 ms | Late finishes | CPU, one core = 100% | Tree RSS MiB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Native | 0.1034 | 0.6698 | 2.761% | 6.837% | 43.26% | 501.5 |
| Newton CPU | 0.2650 | 0.8145 | 14.494% | 31.781% | 75.14% | 880.6 |

The table reports medians of three per-run values. Against the earlier
`2dd357b` series, median P99 fell from 0.8122 and 1.0647 ms. The raw
[trial table](ut27-data/cpu-station.csv) includes the initial delay and cost
of the most delayed step. Even a short computation finishes late if it first
has to wait behind an overrun. This host provides no scheduling guarantees.

![Step computation](ut27-data/compute.svg)
![Miss fractions](ut27-data/deadlines.svg)
![Start delay versus computation](ut27-data/worst-lateness.svg)
![Process resources](ut27-data/resources.svg)

## Different workloads

A separate 60 s continuous-input window per engine yielded 120,000
completed steps each. Native had 469 panel PWM changes, P99 0.6355 ms
and 2.405% over budget. Newton had 454 changes, P99 0.8345 ms and 13.699%
over budget. At `7553342` those P99 values were 0.7114 and 0.9444 ms,
with 3.333% and 25.671% over budget. All four windows ended disarmed.
Panel changes are observations at the panel rate. They are not ESC packet counts.

Three unpaced, 20,000-step CFD/Zenoh runs without the flight controller
gave 9,983.6 and 4,081.4 steps/s, up 0.19% and 31.71% from `7553342`.
The Newton 1.9 CPU solver checks a probe against its own control conversion
at setup before copying direct actuator and world COM load slots. The
other inputs use the original implementation. The optimization retains
both Newton state conversions and the solver step. It depends on a private
method pinned to 1.9.0. A 64-step randomized comparison verified position,
velocity and acceleration against the original control path.

The Python phase profiler counted seven Warp launches per Newton step before
and three afterwards. Full tracing delayed the heartbeat. Limiting the
profile to 500 ticks allowed both managed link checks to complete. Profile
durations include substantial instrumentation overhead. In the first
Newton dynamic run, each of the four FCU slots in the 20-tick schedule had a
median above 0.5 ms. One slot also updates the motors. The next slot performs
the deferred ray fan on a frozen scene. This adds up to one physics tick to
sonar delivery, outside the measured Zenoh put-to-callback interval. Python
sensor and JSON work, the remaining state conversion kernels and the sonar
fan still share the step budget. OS scheduling, garbage collection and
thread contention were not separately identified. Changing the 400 Hz
feed or relaxing the 1% threshold would change the experiment.

## Reference audits

On the 1,128 non-deadband calibration rows up to 20 V, 11 rows differed
above 1e-6 in each of RPM, thrust and current. The monotone RPM envelope
and the outermost PWM selected for saturated knots give maximum discrepancies
of 12.38 RPM, 1.735 N and 1.62 A. This is a consistency audit of reused
manufacturer data. Rotor time constants remain priors. The eight sealed
proxies sum to 7.992 L, compared to 10.012 L for neutral buoyancy. Scaling
the submerged fraction to the latter preserves trim by construction.
No inference about real hull volume or leak paths follows from that match.

![Motor response](ut27-data/motor_response.svg)
![Sealed displacement](ut27-data/immersion.svg)
![CoB movement](ut27-data/cob_shift.svg)
![Restoring moment](ut27-data/restoring.svg)

The archived [training-only selection](real2sim-score.md) reproduces the
previous DFKI candidate. 10 s relative-depth RMSE falls from 0.55832 to
0.34385 m while both 1 s and 3 s errors increase. None of the archived
1 ms training replays qualified under the separate 0.5 ms cost gate.
The [frontier](calibration-frontier.md) cannot demonstrate closed-loop
feasibility. See the [failed surface qualification](foam-surface.md) and
[analytical sphere test](forced-sphere.md) for CFD and inertia limits.

![Depth error](ut27-data/depth.svg)
![Training accuracy and cost](ut27-data/frontier.svg)

## Reproduction

Use a fresh directory on the pinned revision. Run with the project virtual
environment, the local ArduPilot root and single-threaded BLAS. The gate
returns a failure status after writing the complete observations.

```bash
export REV=adbd8d4a1ae4c6997b3c9049540d141805b6a37d
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir "$out"
echo "$REV" > "$out/revision.txt"
for t in newton-mujoco-1 mujoco-1 mujoco-2 newton-mujoco-2 newton-mujoco-3 mujoco-3; do
    bash tools/qualify_station.sh "$out/$t" "${t%-*}" 600 bluerov2_cfd || exit 1
done
.venv/bin/python -m tools.station_trial_report "$out" "$out/report" --require-targets
```

For the distinct dynamic workload set `STATION_DYNAMIC=1` and use a new
output path per engine with 60 seconds. For each unpaced sample use
`make headless ARGS="--engine $engine --profile bluerov2_cfd --zenoh --steps 20000 --unpaced"`.
The command `.venv/bin/python tools/check_cpu_reference.py "$ref"` produces
the reference CSVs, SVGs and metadata. Local raw archives and failure logs
are in `/home/khm/UUV-SIM/stage3-cpu-b9e6db6`. See
[station plots](station-plots.md) for the separate plotting command.
