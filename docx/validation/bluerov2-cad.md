# BlueROV2 Standard CAD profile

Use `make blue` for CPU or `make blue DEVICE=cuda GRAPH=1` for the RTX station. Both select `bluerov2_cad` on the six-motor BlueROV2 Standard. The existing `make viser` profile and previous replay profiles remain available. Follow the [station setup](../communication.md#viser) before launching the local ArduSub simulator.

For the latest results, see [sensor timing](#live-sensor-scheduling), [30 s replay](#thirty-second-replay-with-a-frozen-fit), [finer immersion](#finer-immersion-and-rigid-body-inputs) and [repeated station runs](#repeated-station-runs).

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

## Live sensor scheduling

A short instrumented run on the six-motor CAD station isolated an expensive A50 capture and the subsequent Ping360 scan. Over 25,000 physics ticks the median IMU update took 74 µs and the median Ping360 call took 234 µs. A50 processing including geometry had a 520 µs P99 across the 5,000 calls at controller cadence. These inclusive measurements include instrumentation. The following table uses separate uninstrumented 60 s dynamic runs on the same host.

The new path reuses a rank check for each observed A50 beam subset, shares one modeled attitude rotation, caches the sonar noise envelope, and batches IMU random draws in their original order. The FCU update remains configured at 400 Hz in both modes. The existing staged mode processes independent observations one physics tick later and sonar two ticks after capture. It preserves the capture time. Use `UUV_STAGE_OBSERVATIONS=1 make blue` to try this tradeoff. The regular station still uses immediate delivery.

| Revision | Mode | Steps | P50 (ms) | P95 | P99 | P99.9 | Max | Compute >0.5 ms | Late finish |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 5c06252 | CPU | 120,000 | 0.187 | 0.502 | 0.713 | 1.149 | 1.919 | 5.16% | 11.47% |
| b6b4555 | CPU | 120,000 | 0.186 | 0.511 | 0.734 | 1.088 | 2.770 | 5.77% | 12.31% |
| b6b4555 | CPU staged | 120,000 | 0.200 | 0.463 | 0.600 | 0.886 | 1.481 | 2.81% | 7.37% |
| 5c06252 | CUDA Graph | 120,000 | 0.340 | 0.626 | 0.781 | 1.255 | 2.048 | 25.04% | 37.33% |
| b6b4555 | CUDA Graph | 120,000 | 0.336 | 0.638 | 0.774 | 1.158 | 2.022 | 24.53% | 36.87% |
| b6b4555 | CUDA Graph staged | 120,001 | 0.354 | 0.633 | 0.774 | 0.972 | 1.535 | 25.18% | 38.84% |

All six runs had changing PWM, six neutral channels at the end, confirmed disarm, zero observed clock or sensor sequence gaps and zero decode errors. The staged CPU run had the lowest P99. The immediate CPU path had a slightly higher P99 after the change. CUDA staging increased the overrun fraction. None met both timing criteria. One trial per condition cannot isolate the effect of noise and scheduling. Compare the actual revision, mode, hardware, workload and duration before interpreting differences.

For an existing station directory run `$p -m tools.blue_tick_report DIR [DIR ...]`. The report checks the stored timing against the raw trace, keeps each trial separate and identifies the profile and staging setting from the log. The five groups use absolute trace index modulo five. A group alone does not establish which function caused a delay.

## Thirty-second replay with a frozen fit

Use the same `bags`, `p`, heave and yaw directories from the reproduction steps above. Choose a fresh destination. This command checks the upstream fit, writes the trial contract, selects only from the training logs and freezes the choice before running the regression pairs.

```bash
"$p" -m tools.blue_horizon_fit "$bags" "$out/heave" "$out/yaw" "$out/horizon" --workers 6
```

Revision `8540c8a` tested 27 profiles on random, circle, 5 m, 10 m and 15 m. Each 30 s window starts one second into the common interval. Both profiles initialize motor state from earlier PWM and voltage and use the recorded inputs from that point. The model receives no subsequent pose or pressure corrections. Training excludes contact, requires yaw and depth RMSE to stay at or below the prior values and allows at most 5% more yaw-rate RMSE. Among eligible profiles the minimum sum of squared RMSE ratios wins.

The first 15 profiles, which varied yaw parameters and heave damping, retained the prior. The expanded search included symmetric buoyancy offsets. The selected `joint-b+0.0050` scales the prior yaw torque by 1.15 and linear yaw damping by 1.30, and adds 0.005 to the buoyancy scale. On training logs yaw RMSE fell from 0.38886 to 0.35935 rad and relative-depth RMSE from 0.33771 to 0.27847 m.

The following results pool paired samples on four previously studied recordings. Bias is the mean signed simulation error. Relative depth is the pressure residual minus its initial value, divided by 9,806.65 Pa/m.

| Signal | Samples per profile | Prior RMSE | Selected RMSE | Prior bias | Selected bias |
| --- | ---: | ---: | ---: | ---: | ---: |
| Yaw (rad) | 12,000 | 0.78102 | 0.71134 | +0.23717 | +0.23553 |
| Relative depth (m) | 1,200 | 0.41100 | 0.37322 | +0.08143 | −0.03978 |
| Yaw rate (rad/s) | 6,000 | 0.16897 | 0.17115 | +0.01576 | +0.01456 |

![Signed yaw and depth residuals across four 30 second replays](blue-30s.png)

Both sets of regression windows had zero contact steps. Yaw and depth RMSE fell by 8.92% and 9.19% overall. The 7 m depth RMSE rose from 0.53978 to 0.62821 m and serpentine yaw RMSE rose from 0.35675 to 0.35999 rad. Pooled yaw-rate RMSE rose by 1.29%. These logs are regression evidence. The [selected parameters](blue-offline-candidate.json) remain offline pending independent trials. The live station retains its installed parameters.

## Finer immersion and rigid-body inputs

Launch the opt-in profile with `make viser ARGS="--profile bluerov2_cad_fine"`. The original `make blue` geometry is unchanged. Revision `bbe3c19` divides each float region into 12 by 4 strips, up from 6 by 2, for 206 total solids including the same 14 housing and dome sections. Both profiles retain open thruster wells, 46 contact shapes, an 8.841 L geometric envelope and the same configured neutral displacement.

Run `"$p" -m pytest -q -s tests/test_blue_refinement.py tests/test_blue_mass_properties.py` to check volume, openings, partial immersion, body parameters and stability guards. Against the sampled 2 mm cover grid at 28 waterline and attitude combinations, the RMS immersed-fraction error fell from 0.006034 to 0.004456. The RMS error in fraction times centroid fell from 0.606 to 0.458 mm. These checks quantify discretization against the same source mesh. Physical displaced volume and mass distribution still need measurements.

For a bundled CAD pool an optional `cad_body` object specifies all three fields together. Supply positive `mass_kg`, three base-frame `com_m` coordinates (forward, left, up), and three positive, axis-aligned principal moments `inertia_kg_m2` about that center, satisfying the triangle inequalities. The generated scene keeps each set separate. Use the existing `added_mass_linear` (kg) and `added_mass_angular` (kg m²) diagonals for added mass. The conservative feedback bound uses body mass and the smallest principal inertia. A change in mass does not automatically identify the sealed volume, trim, tether forces or hydrodynamic coefficients.

The paired trials used the same inputs and initialized states on both devices, a 0.5 ms timestep, 0.1 s warmup and one run per device. Position RMSE uses Euclidean separation and peak is the largest instantaneous separation. The first three cases used the fine profile. Timings here exclude station I/O and pacing.

| Case | Time | Position RMSE (mm) | Peak (mm) | Attitude RMSE (rad) | CPU P99 (ms) | GPU P99 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| PWM cycle | 4 s | 0.05263 | 0.07704 | 6.26e-7 | 0.203 | 0.363 |
| Tilted waterline | 2 s | 0.00811 | 0.00964 | 2.24e-7 | 0.224 | 0.378 |
| Floor approach | 2 s | 0.11833 | 0.19338 | 2.21e-5 | 0.210 | 0.411 |
| Synthetic decay | 2 s | 0.00127 | 0.00219 | 2.81e-7 | 0.234 | 0.369 |

Both devices recorded 31 floor contact ticks. All four cases had zero contact-presence mismatches. For reproduction, use the earlier `tools.vehicle_trial run` loop with `--profile bluerov2_cad_fine`. The additional decay case uses `--scenario decay --seconds 2 --profile synthetic --profile-file PATH`. The synthetic fixture starts from `bluerov2_standard` with CAD displacement and refinement enabled. Its test values are 10.4 kg, center [0.002, −0.001, 0.012] m, inertia [0.12, 0.20, 0.28] kg m² and added diagonals [0.3, 0.2, 0.4] kg and [0.001, 0.002, 0.001] kg m². They exercise nonzero coefficients and do not represent a vehicle measurement.

## Repeated station runs

On 15 December 2026, four dynamic 120 s intervals ran sequentially from revision `263330a` with `bluerov2_cad_fine`, local ArduSub SITL, Viser and Zenoh. The host used a Ryzen 9 9950X3D and RTX 5080 with MuJoCo 4.1.0, Newton 1.9.0, Warp 1.20.1 and MuJoCo Warp 4.1.0. The order reversed for the second pair. Both devices used immediate delivery for the comparison. The station ran at 0.5 ms per physics step with CUDA Graph enabled only on the GPU. Each measurement starts at the dynamic control event after startup.

| Device | Trial | Steps | Rate (Hz) | RTF | P50 (ms) | P95 | P99 | P99.9 | Max | Compute >0.5 ms | Late finish |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| CPU | 1 | 240,000 | 2,000.00 | 1.00000 | 0.183 | 0.485 | 0.694 | 1.028 | 1.913 | 4.09% | 9.94% |
| CUDA Graph | 1 | 240,000 | 2,000.00 | 1.00000 | 0.336 | 0.603 | 0.731 | 1.091 | 2.034 | 24.58% | 34.38% |
| CUDA Graph | 2 | 240,000 | 2,000.00 | 1.00000 | 0.337 | 0.614 | 0.754 | 1.131 | 1.998 | 24.86% | 35.57% |
| CPU | 2 | 240,000 | 2,000.00 | 1.00000 | 0.181 | 0.485 | 0.673 | 1.097 | 2.348 | 4.05% | 9.69% |

![P99 and compute overruns in all ten live trials](blue-live-timing.png)

In every run, PWM changed during the maneuver, all six channels returned to neutral and the vehicle ended disarmed. The clock, IMU, Bar30, DVL and Ping360 had no observed sequence gaps or decode errors. Subscriber counts span the monitoring interval including startup. They cannot establish the timing of every delivery. The raw physics traces establish average step rate and compute-time percentiles separately. **None of these runs met either live target** (P99 at most 0.5 ms and less than 1% of steps over budget). The longer runs also changed the immersion grid, so they cannot isolate its cost. Two runs per device leave long-duration stability open.

The [aggregate measurements](blue-followup.json) include revisions, warmup durations, input and trace hashes, sensor counts, numerical comparisons and recording-level errors. Raw station traces and datasets remain local. To reproduce, use the earlier environment and a fresh output directory. Set `ARDUPILOT_ROOT` to the local build when needed.

```bash
export UUV_STEP_SPIN_US=0 UUV_STAGE_OBSERVATIONS=0 STATION_DYNAMIC=1
for name in 1-cpu 1-cuda 2-cuda 2-cpu; do
    STATION_DEVICE=${name#*-} bash tools/qualify_station.sh "$out/long-$name" newton-mujoco 120 bluerov2_cad_fine || exit 1
done
"$p" -m tools.blue_tick_report "$out"/long-{1-cpu,1-cuda,2-cuda,2-cpu}
```
