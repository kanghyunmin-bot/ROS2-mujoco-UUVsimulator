# BlueROV2 Standard CAD profile

Use `make blue` for CPU or `make blue DEVICE=cuda GRAPH=1` for the RTX station. Both select `bluerov2_cad` on the six-motor BlueROV2 Standard. The existing `make viser` profile and previous replay profiles remain available. Follow the [station setup](../communication.md#viser) before launching the local ArduSub simulator.

## What the geometry represents

The renderer retains the registered BlueROV2 meshes. A separate contact model has 46 hull shapes. It includes twelve side-frame rails, four float covers and four open guard segments for each of the six T200s. In both bundled pools these shapes replace the corresponding contacts at startup. Custom scenes keep their own contacts and must provide the registered BlueROV2 meshes and mounts for this displacement profile.

The 10 mm projection of the two side plates contains 1,488 occupied cells. Coverage rose from 1,196 to 1,417 cells, and extra cells outside the projected plates fell from 874 to 119. The same projection determines the rail locations, so the percentages describe fit to the input. They do not quantify whole-vehicle accuracy. Contact tests use a 2 mm radius sphere in side openings, on rails, around guards and through both vertical motor wells.

![Side contacts, fraction submerged and movement of the buoyancy center](blue-cad.png)

Buoyancy uses 48 rectangular strips covering the four float regions and 14 circular sections for the two housings, end caps and camera dome. The openings and shrouds contribute no sealed volume. The 8.841 L envelope provides the immersion fraction and change of centroid. The runtime multiplies this fraction by the configured neutral volume (10.012 L) and buoyancy scale. It adds the centroid shift to the configured full-submersion center of buoyancy. Sealed volumes and trim still require physical measurements.

Both devices share the same double-precision clipping functions. CPU records a reusable Warp command. CUDA evaluates the individual cuts in parallel and accumulates the moments in CPU order. No new drag or added-mass coefficients were inferred from visual surfaces. The stock fitted values and measured T200 tables keep their existing roles.

## Recorded motion

The offline experiment keeps the previously fitted heave parameters, applies the CAD profile to the DFKI pool and compares two starts. The reference has a zero motor state. The candidate integrates up to one second of previous PWM and terminal voltage at 80 Hz. It uses the reference start when less than 0.8 s is available. Actual initial rotor speeds are unobserved.

The training set contains 15 windows from five runs. The training objective selected the history-based start before the four regression runs were read. These recordings have been studied previously. The 10 s comparison uses 12 windows, four without enough history. The paired 30 s runs start one second after the first common timestamp. The two durations sample different parts of the maneuvers.

| Duration | Initial state | Yaw RMSE (rad) | Yaw bias (rad) | Absolute yaw P95 (rad) | Yaw rate RMSE (rad/s) | Relative depth RMSE (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 10 s | Zero | 0.86217 | 0.39438 | 2.19045 | 0.300674 | 0.30075 |
| 10 s | History | 0.85577 | 0.39105 | 2.17987 | 0.300143 | 0.29835 |
| 30 s | Zero | 0.78113 | 0.23651 | 1.56449 | 0.168966 | 0.41091 |
| 30 s | History | 0.78102 | 0.23717 | 1.56449 | 0.168967 | 0.41100 |

![Recorded yaw and pressure residuals with paired RMSE results](blue-residuals.png)

The 10 s improvements were small and the 30 s depth RMSE and yaw bias increased. The candidate remains offline. Recorded pressure gives changes in depth, and the attitude and angular rate channels support rotational residuals. No measured horizontal positions or linear velocities were available for scoring.

## CPU and GPU checks

Tests ran on a Ryzen 9 9950X3D and an RTX 5080 with Newton SolverMuJoCo at 0.5 ms per step. Replay used identical scene, profiles, initial states and PWM hashes. Position error is the RMS Euclidean distance between the two simulated base origins. The attitude measure uses the relative quaternion angle.

| Input | Duration | Position RMSE (mm) | Attitude RMSE (rad) | CPU P99 (ms) | GPU P99 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| PWM cycle | 4 s | 0.05263 | 6.28e-7 | 0.237 | 0.385 |
| Tilted waterline | 2 s | 0.00106 | 2.31e-7 | 0.231 | 0.363 |
| Floor approach | 2 s | 0.11833 | 2.23e-5 | 0.265 | 0.412 |

The floor approach produced 31 contact ticks on each host query scene and zero contact presence mismatches. MJWarp previously exceeded its 48 contact slots at tick 323. This profile reserves 128 slots per world and still checks overflow after each integration. The maximum absolute difference between individual thrust commands in the PWM cycle was 4.3e-7 N.

Separate before/after runs at the tilted waterline reduced CPU P99 from 2.059 to 0.230 ms over 1 s and GPU P99 from 0.911 to 0.404 ms over 2 s. Both runs excluded the initial 0.1 s from timing. The saved state arrays matched exactly within each optimization pair. These are single-run measurements.

![Physics-only P99 and live station timing](blue-runtime.png)

The local station ran one 60 s dynamic interval per device after startup, both from revision `3b2348f`. The earlier CPU check used revision `0ca0671` and yielded 0.954 ms P99. The table reports the matched revision. Both runs ended disarmed, with no observed gaps in the clock, IMU, Bar30, DVL or Ping360 stream sequences. The maneuvers were closed loop, so they do not provide paired numerical reference trajectories.

| Station | Steps | Rate (Hz) | RTF | P50 (ms) | P95 (ms) | P99 (ms) | P99.9 (ms) | Computation over 0.5 ms | Late finishes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| CPU | 120,000 | 2,000.00 | 1.00000 | 0.200 | 0.643 | 1.024 | 1.618 | 12.56% | 21.19% |
| CUDA Graph | 120,000 | 2,000.00 | 1.00000 | 0.345 | 0.770 | 1.053 | 1.780 | 25.49% | 55.21% |

Grouping trace indices modulo five, offsets 0 and 1 accounted for 96.1% of CPU and 98.7% of GPU computation overruns. This points to the 400 Hz part of the loop and the following tick for profiling. It does not isolate individual function costs.

**Both live runs missed the P99 and overrun targets.** The 0.5 ms limit applies to a single computation, while late finishes also include scheduling delays. The 60 s checks do not establish sustained performance over longer runs. These measurements use the station profile, separate from the offline fit.

## Reproduce

Use a fresh output directory with the repository virtual environment. Run one timing trial at a time. The station tests require the local ArduSub build and free loopback ports.

```bash
p=.venv/bin/python
out=$(mktemp -d)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
"$p" -m tools.blue_collision "$out/inspect" --shrouds
for device in cpu cuda; do
    for scenario in cycle partial floor; do
        duration=2
        if [ "$scenario" = cycle ]; then duration=4; fi
        "$p" -m tools.vehicle_trial run "$out/$device-$scenario" --engine newton-mujoco \
            --device "$device" --profile bluerov2_cad --scenario "$scenario" --seconds "$duration" --warmup .1
    done
    STATION_DEVICE="$device" STATION_DYNAMIC=1 bash tools/qualify_station.sh \
        "$out/live-$device" newton-mujoco 60 bluerov2_cad
done
```

For calibration, point `bags` at the local DFKI data. The first three commands prepare the frozen inputs. Reuse matching folders when already available. No step writes into the installed profiles.

```bash
"$p" -m tools.refit_heave search "$bags" "$out/heave" --workers 6
"$p" -m tools.refit_heave confirm "$bags" "$out/heave" --engine newton-mujoco
"$p" -m tools.yaw_refit "$bags" "$out/heave" "$out/yaw" --workers 6
"$p" -m tools.blue_initial_fit "$bags" "$out/heave" "$out/yaw" "$out/fit" --workers 6
"$p" -m tools.blue_initial_fit "$bags" "$out/heave" "$out/yaw" "$out/fit" --workers 6 --long-check
```
