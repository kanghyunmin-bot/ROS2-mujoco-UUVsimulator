# BlueROV2 Standard CAD profile

Use `make blue` for CPU or `make blue DEVICE=cuda GRAPH=1` for the RTX station. Both select `bluerov2_cad` on the six-motor BlueROV2 Standard. The existing `make viser` profile and previous replay profiles remain available. Follow the [station setup](../communication.md#viser) before launching the local ArduSub simulator.

For the latest results, see [live CPU and CUDA deadlines](#live-deadlines-on-cpu-and-cuda), [application checks](#unchanged-ros-2-applications-on-local-sitl), [sensor timing](#live-sensor-scheduling), [30 s replay](#thirty-second-replay-with-a-frozen-fit), [finer immersion](#finer-immersion-and-rigid-body-inputs) and [repeated station runs](#repeated-station-runs).

## What the geometry represents

The renderer retains the registered BlueROV2 meshes. A separate contact model has 46 hull shapes. It includes twelve side-frame rails, four float covers and four open guard segments for each of the six T200s. In both bundled pools these shapes replace the corresponding contacts at startup. Custom scenes keep their own contacts and must provide the registered BlueROV2 meshes and mounts for this displacement profile.

The 10 mm projection of the two side plates contains 1,488 occupied cells. Coverage rose from 1,196 to 1,417 cells, and extra cells outside the projected plates fell from 874 to 119. The same projection determines the rail locations, so the percentages describe fit to the input. They do not quantify whole-vehicle accuracy. Contact tests use a 2 mm radius sphere in side openings, on rails, around guards and through both vertical motor wells.

![Side contacts, fraction submerged and movement of the buoyancy center](blue-cad.png)

Buoyancy uses 48 rectangular strips covering the four float regions and 14 circular sections for the two housings, end caps and camera dome. The openings and shrouds contribute no sealed volume. The 8.841 L envelope provides the immersion fraction and change of centroid. The runtime multiplies this fraction by the configured neutral volume (10.012 L) and buoyancy scale. It adds the centroid shift to the configured full-submersion center of buoyancy. Sealed volumes and trim still require physical measurements.

Both devices share the same double-precision clipping functions. CPU records a reusable Warp command. CUDA evaluates the individual cuts in parallel and accumulates the moments in CPU order. No new drag or added-mass coefficients were inferred from visual surfaces. The stock fitted values and measured T200 tables keep their existing roles.

## Matched Standard-six open-loop regression

On 18 December 2026 we compared the Newton MuJoCo CPU CAD plant with Stonefish 1.5 using processed [DFKI BlueROV2 v3 observations](https://zenodo.org/records/17360027) (CC BY 4.0). Both received the same measured release and six T200 force histories reconstructed from held PWM and voltage. We retained one second of motor history, refreshed forces at 80 Hz, integrated at 2 kHz and scored at 10 Hz. After release neither engine received measured state updates. The vehicle was fully submerged in still water with no modeled tether force. Low measured tension does not establish zero load at the vehicle.

The four configurations each used the same 11-parameter bounds and 27 proposals per fit. Each had a joint fit on six three-second starts from random and circle and two single-record fits. We froze all twelve fits before opening the regression inputs. Six-second shifts within the two source recordings provided four development checks. At five seconds, fitting only the opposite recording gave 27.11° CAD and 29.73° Stonefish attitude RMSE on those four starts. Neither primary model pair completed either 30-second shifted comparison. All twelve nonoverlapping serpentine starts met the input requirements. This recording was excluded from these fits but had been examined previously. There were no new independent recordings.

### Common complete starts

Each cell gives cumulative RMSE with equal weight per start. The attitude metric uses the shortest three-dimensional rotation angle. Yaw uses wrapped Euler differences. Relative depth uses the rotated Bar30 site. Both models must reach the stated horizon. No extrapolation or replacement starts were allowed.

| Horizon | Paired starts | CAD attitude | Stonefish attitude | CAD yaw | Stonefish yaw | CAD depth | Stonefish depth |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 s | 12/12 | 9.08° | 7.06° | 5.18° | 1.93° | 0.024 m | 0.017 m |
| 5 s | 12/12 | 26.43° | 17.53° | 21.77° | 9.39° | 0.072 m | 0.099 m |
| 10 s | 11/12 | 37.06° | 20.43° | 34.55° | 14.33° | 0.135 m | 0.213 m |
| 30 s | 6/12 | 71.36° | 49.54° | 70.67° | 48.01° | 0.407 m | 0.476 m |

At five seconds CAD improved from 41.35° to 26.43° and Stonefish from 37.12° to 17.53°. Fitted CAD had lower error on three starts. Leaving out one start at a time put the CAD excess over Stonefish between 1.49% and 60.44%. At 30 seconds only four starts had all four pre- and post-fit traces. On that fixed subset CAD went from 67.29° to 67.90° and Stonefish from 42.78° to 31.51°. These subsets and one shared recording limit interpretation.

Fitted CAD completed seven runs, reached a COM boundary four times and made contact once. Stonefish completed seven and reached a boundary five times. The native adapter used COM bounds without the same tank-wall contact model. CAD missed the zero-contact target. Only Stonefish met the one-second cumulative yaw target of 2°. Both missed the five- and 30-second targets of 5° and 15° and the 30-second depth target of 0.15 m.

### Sensitivity and timing

The separate surface-drag model retained CAD buoyancy and evaluated 96 nonzero-area stations. After its own matched fit it reduced five-second attitude RMSE from 26.43° to 21.65° on the same 12 starts, with lower error on 11. For the 51 samples with absolute measured body yaw rate at least 30°/s, yaw-rate RMSE fell from 28.44 to 19.38°/s. For 549 slower samples it rose from 3.57 to 3.70°/s. Stonefish scored 9.30 and 4.54°/s respectively. Disabling external added mass in Stonefish and refitting changed its five-second attitude error from 17.53° to 18.25°. The two simulated effective masses were 49.105 and 10.012 kg. The refit prevents attribution to inertia alone.

Across the joint-fit CAD evaluation steps, unpaced CPU compute P99 was 0.119 ms and the maximum was 0.374 ms. None of 731,355 steps exceeded 0.5 ms. The native Stonefish run reported about 0.655 ms per step on average, without a per-step distribution. The measurements exclude real controller scheduling, firmware latency and sensor delivery. See [live timing](#live-deadlines-on-cpu-and-cuda) for the separate workload.

### Verify a local archive

Set `STUDY` to the completed R139 archive and `DIGEST` to the independently retained SHA-256 of its `results.sha256` manifest. From the simulator root run

```bash
.venv/bin/python -m tools.blue_open_loop "$STUDY" --sha256 "$DIGEST"
```

The reader verifies the archived regression split, joint fit records, common inputs, stop events and reported paired attitude, yaw, horizontal and pressure-depth errors. It reads stored traces without importing study code, training or advancing either solver. It omits RMSE when no paired starts complete a horizon. Append `--export-cad new-profile.json` to create a separate `transfer` profile after verification. Existing paths are refused. This export is specific to the study and does not change the default profile.

## DFKI tracking start

The standalone six-thruster replay supports a measured horizontal start.
Use it only when the tracked point represents `base_link` and tracking
coordinates, origin and clock are registered to the scene. The code does
no clock, mounting or map registration. The input uses offline interpolation.
Choose a new output directory for each command.

```bash
tools=uuv_mujoco/real2sim
.venv/bin/python "$tools/prepare_dfki_bluerov2.py" "$raw/random" "$prepared" \
    --trial random --tracking-start
depth=$(.venv/bin/python -c 'import json,sys; print(json.load(open(sys.argv[1]))["initial_pressure_depth_m"])' "$prepared/metadata.json")
.venv/bin/python "$tools/replay_bluerov2_dfki.py" --real "$prepared/real.csv" \
    --pwm "$prepared/pwm.csv" --voltage "$prepared/voltage.csv" --depth-m "$depth" \
    --depth-reference pressure --tracking-start --output "$replay"
```

The preparation flag appends tracking XY in metres and world velocity XYZ
in metres per second to `real.csv`. The replay flag reads that first row,
uses onboard roll, pitch, yaw and body rates, and rotates world velocity
into the same body frame. Height comes from the requested depth reference.
An incomplete first row, unavailable Bar30 site for pressure mode, or
release mismatch stops the run. Check `tracking_start` in `run.json` for
the raw pose, velocity and errors before the first physics step. This is
an initial condition check. It cannot establish subsequent tracking accuracy.
Omitting both flags preserves the original CSV layout and starting convention.

## Passive body resistance on CPU

For a local six-channel measured-command replay, the Python CPU body transfer
hook can take a `PassiveBodyResistance` object in place of the original two
transfer coefficients. Both use the water-relative body twist at the center
of mass in forward, left, up coordinates. Use the same import root as the
runtime, `sim.physics.passive_body`. The caller supplies all coefficients.

The linear 6 by 6 matrix must be symmetric positive semidefinite. Each
quadratic coefficient must be nonnegative. An optional low-rate yaw term
uses the monotone turn law. An `Exchange(i, j, driver, scale, absolute)`
contributes a matched pair of forces or moments with zero net power. The
solver applies immersion once. Supply zero background damping on the axes
already modeled and disable overlapping memory, lift and residual terms.
The separate transverse-disk model uses signed motor forces in newtons.

No shipped profile selects this object. The six-axis measurements, live
deadlines and generalization must be checked separately for each application.
Run `python -m pytest tests/test_passive_body.py tests/test_experimental_loads.py`
in the project environment to check the energy and input contracts.

## Voltage sampling for recorded motion

By default, `--thruster-voltage-trace` interpolates in time between the previous and next voltage samples. This uses a later measurement. To reproduce the voltage known at each motor update, add `--thruster-voltage-hold-max-age-s` with a positive age limit in seconds. For example, with a 0.15 s limit a sample at 0.10 s still supplies the update at 0.24 s. In the absence of a new sample, an update at 0.26 s fails. The measured T200 curves still interpolate across supply voltages.

The CSV starts at zero. Align its first actual measurement using `--thruster_voltage_time_offset_s`. Use a negative offset when the first sample arrived before release. For example, a first sample from 80 ms before simulation time zero uses `--thruster_voltage_time_offset_s=-0.08`. Keep the true sample age. The selector checks time zero and refuses a missing or stale initial voltage. The same rule applies at each motor update. A sidecar with `outside_trace=error` also rejects updates after the final sample. Unverified voltage logs retain their original provenance.

This option only changes voltage sampling. The timing of command, pose and sensor streams must be checked separately. Past-only sampling does not validate an ESC measurement or establish replay accuracy.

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

The 10 s improvements were small and the 30 s depth RMSE and yaw bias increased. The candidate remains offline. Recorded pressure gives changes in depth, and the attitude and angular rate channels support rotational residuals. These four-topic bags lacked measured horizontal positions and linear velocities. The [motion audit](#matched-replay-and-motion-reference) uses the separate optical records.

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

## Unchanged ROS 2 applications on local SITL

The 15–16 December 2026 checks used BlueROV2 Standard CAD, its six T200 channels, Newton MuJoCo, ROS 2 Humble with Fast DDS restricted to localhost, and MAVROS 2.17.0. The physical AUV workspace supplied the KMU26 A50 driver, velocity and pressure bridges, EKF, joystick executable and original EKF YAML. The [evidence record](blue-package.json) contains SHA-256 digests, trial measurements and limitations. Neither a physical BlueROV2 installation of these builds nor Pixhawk timing has been verified.

![Joystick outage, paired physics, DFKI residual changes and application processing times](blue-package.png)

### Sensor and filter checks

The original CPU tests started from `c34101f`. Generic Zenoh topics alone produced zero application outputs. Adding the A50 TCP device gave 159 driver and 157 twist samples. Adding the launch transform gave 156 filtered samples from velocity alone. Direct MuJoCo with ROS gave 236 filtered samples but started with 15 zero-stamped driver and 13 zero-stamped twist messages. All four lacked the fused IMU stream.

The new checks used the [loopback setup and pressure adapter](../communication.md#local-package-checks). The physical pressure bridge zeroes the first sample and publishes positive-up displacement in `odom`. Every reported depth paired with a stamped Bar30 measurement. All delivered twists preserved their A50 velocity and stamp before the single FRD-to-FLU transform. Missing twists include initial acquisition, rejected measurements and reacquisition. The baseline CPU test recovered from a three-beam event. The driver stamps at processing time, typically 30 ms after simulated capture. Each matching driver vector was checked against the independently published generic FLU sample. Sensor time and delivery time have different meanings here.

Start the adapter once the local Zenoh endpoint is listening. Use the same ROS distribution for the adapter, monitor, drivers and filter. Run the MAVROS executable in the stock Humble environment with the original plugin and time YAMLs. The full workspace overlay crashed during plugin startup. The isolated run excluded the unavailable custom `vision_position_delta` plugin. The original filter does not subscribe to it. Raw IMU and pressure from the FCU are separate from the modeled Bar30 stream. MAVROS supplies fused attitude and angular rate on `/mavros/imu/data`. Time synchronization was set to `NONE` with simulation time enabled. The cross-distribution serialization warnings disappeared in the all-Humble graph.

The EKF subscribed to `/dvl/twist`, `/depth/pose`, `/mavros/imu/data`, clock, parameter events and set-pose. It was the only filtered odometry publisher. In six isolated synthetic runs, dropping one stream at a time from 3 to 6 s removed its response. With the stream present, the responses were −1.0000 m, +0.4013 m/s and +0.5000 rad. Differences after recovery were below 0.000001 m, 0.00045 m/s and 0.000001 rad respectively. Output averaged 29.98–30.02 Hz. This measures filter behavior on controlled inputs.

For passive recording, source the application overlay with the A50 and MAVROS message definitions. Start before the command sequence, in a dedicated local domain. The probe has no publishers for vehicle commands. RC override lacks a header, so the probe uses the last observed clock stamp. Other stamps are preserved, including repeated and zero values. The report inspects the longest active command gap of at least one second. A null delay means the corresponding transition was not established during that gap. Verify single ownership and coverage before interpreting any result.

```bash
python3 ros2/blue_package_probe.py --duration 55 --output "$out/live.json"
.venv/bin/python tools/blue_package_report.py "$out/live.json" --warmup 14
```

### Two firmware builds and two devices

Use a fresh SITL state directory and the build's own `Tools/autotest/default_params/sub.parm`. Both parameter exports had `FRAME_CONFIG=1` and motor functions 33 through 38 in order. The separate [Nereo flight configuration](https://github.com/Seattle-Aquarium/CCR_ROV_survey_methods/blob/a4b3d25432a10ce277912d37bd562d2eb962e54f/rov_flight_ops/vehicle_parameters/nereo.params) was rejected as an eight-motor mapping. No Nereo settings were loaded.

The simulator received JSON servos on loopback 15802 and sent sensors on 15803. The FCU sent MAVLink to distinct loopback UDP ports for MAVROS (15620), passive plant telemetry (15621) and the parameter snapshot (15622). Direct command fallback was disabled. MAVROS sent as system 1. The simulation-specific GCS identifier was 1, attitude stream 50 Hz and RC stream 20 Hz. These were `MAV_GCS_SYSID`, `MAV1_EXTRA1`, `MAV1_RC_CHAN` in 4.8 and `SYSID_MYGCS`, `SR0_EXTRA1`, `SR0_RC_CHAN` in 4.5.7. We disabled the competing simulated radio pulses with `SIM_RC_FAIL=1`. Both exported a three-second pilot timeout. With the simulated radio active, the 4.8 CPU trial returned to neutral without automatic disarm.

Each trial fed Joy to one unmodified `joy2mavros`. The node owned RC override. MANUAL mode, arming, surge, sway, descent, yaw, interruption, resumed reverse motion and final disarm ran through MAVROS and SITL. Observed mean forward, leftward and vertical velocities were approximately +0.695, +0.388 and −0.261 m/s. Positive yaw rates ranged from 1.036 to 1.052 rad/s. The controller did not send a release during the outage. The observed disarm delay is quantized by the heartbeat. All four trials ended disarmed with six outputs at 1,500 µs.

| SITL | Device | EKF Hz after 14 s | Duplicate IMU stamps | PWM neutral during outage | Disarm feedback during outage |
| --- | --- | ---: | ---: | ---: | ---: |
| 4.8.0-dev `6271e15b` | CPU | 29.28 | 46 | 3.02 s | 3.04 s |
| 4.8.0-dev `6271e15b` | CUDA Graph | 29.13 | 48 | 3.02 s | 3.25 s |
| 4.5.7 `30257f01` | CPU | 29.07 | 33 | Absent | Absent |
| 4.5.7 `30257f01` | CUDA Graph | 29.18 | 54 | Absent | Absent |

4.5.7 held the last active PWM throughout the 4.8 s input outage. Its [pilot timeout code](https://github.com/ArduPilot/ardupilot/blob/30257f01185471ab4c1ac544e47d1b4437e44c98/ArduSub/failsafe.cpp#L171-L201) excludes SITL at compile time. This failure applies to the tested simulator. The four ROS clocks had no observed sequence gaps at 100 Hz. The fused IMU still produced duplicate stamps under the simulation clock. Strict time alignment remains open. No retimestamping or sample deletion was used to hide duplicates.

### Matched replay and motion reference

For the separate numerical comparison, hold the most recent 4.8 CPU RCOU record at each 10 ms instant from 17 s inclusive to 47 s exclusive. The largest sample age was 149.9 ms. Apply `3000 - PWM` to channels 1 and 2 once when converting this SITL mixer record to the standard offline ESC layout. The replay wiring reverses those channels. An existing final ESC `commands.csv` already has the required convention. Never feed an unconverted Heavy or DFKI log into this run.

```bash
for device in cpu cuda; do
    graph=--no-cuda-graph
    if [ "$device" = cuda ]; then graph=--cuda-graph; fi
    .venv/bin/python -m tools.vehicle_trial run "$out/$device" --profile bluerov2_cad \
        --engine newton-mujoco --device "$device" "$graph" --seconds 30 --pwm-csv "$out/pwm.csv"
done
.venv/bin/python -m tools.vehicle_trial compare "$out/cpu" "$out/cuda" "$out/comparison.json" \
    docx/validation/ut27-data/numeric-gates.json
```

The position vector RMSE was 0.0335 mm before first contact and 2.9944 mm over 30 s. Maximum separation reached 7.0066 mm. First contact occurred at 21.7350 s on CPU and 21.7345 s on CUDA. Contact presence differed on 155 of 60,000 ticks. Treat this as a contact trial. The CLI comparison checks the recorded input hash and reports the full duration alongside shorter standard horizons.

The public [DFKI archive](https://zenodo.org/records/17360027) supplies pose, linear velocity and marker CSVs outside the four-topic bags. The local archive audit used central-directory sizes and CRCs for 63 inputs. It did not verify the entire ZIP. The audit checks 36 bag source digests and [27 motion digests](blue-mocap-sources.json), locks the training choice and replays the original and frozen candidate for each of nine 30 s windows. Use the same heave, yaw and horizon output directories as above. Under `raw`, each trial directory holds the seven source CSVs. Select a new output directory.

```bash
.venv/bin/python -m tools.blue_motion_audit "$raw" "$bags" "$out/heave" "$out/yaw" "$out/horizon" \
    docx/validation/blue-mocap-sources.json "$out/motion-audit" --workers 2
```

The common 100 Hz grid includes release and the final sample. The maximum interpolation gap is 40 ms for pose and velocity, and 40.01 ms for marker coordinates. Alignment uses only the release pose and marker axes. The circle trial lacked initial alignment. Its body velocity still uses valid instantaneous orientations. The Qualisys origin offset from the model origin is unknown. Position and velocity comparisons are proxies. The four regression windows have already been studied.

| Four-record pooled error | Prior | Candidate |
| --- | ---: | ---: |
| Relative position vector, 10,805 samples (m) | 2.4144 | 2.3842 |
| World velocity vector, 10,734 samples (m/s) | 0.27867 | 0.27449 |
| Body velocity vector, 10,486 samples (m/s) | 0.23498 | 0.23541 |
| Pressure (Pa) | 4,026.84 | 3,651.96 |
| Relative depth at assumed 1,000 kg/m³ (m) | 0.41100 | 0.37322 |
| Relative depth at assumed 1,025 kg/m³ (m) | 0.40097 | 0.36412 |

Relative depth cancels the initial pressure offset. The two densities change the conversion only. Neither is a measured density. The 7 m tether trial worsened from 0.5398 to 0.6282 m at 1,000 kg/m³, serpentine yaw from 0.3567 to 0.3600 rad, and pooled yaw rate from 0.16897 to 0.17115 rad/s. Keep the prior deployed. Each trial produces residual CSVs, trajectory and residual SVGs, coverage, dropped intervals, axis RMSE, bias, absolute P95 and contact counts.

### Application timing and qualification limits

This test runs the external package graph with a separate observer, the simulated TCP driver and ArduSub 4.8.0-dev. It uses the Standard CAD scene, the Ryzen 9 9950X3D and RTX 5080. The earlier station measurements use a different workload. Keep their results separate. All step costs come from the headless trace, starting 14 wall seconds after the first step. The active commands finish during the first minute. Sensors, filtering, firmware and neutral joystick messages continue after disarm.

The original native A50 path built the complete ROS publication state and updated private acoustic geometry at every FCU capture. That revision computes only due geometry and A50 measurements, forwards velocity and dead-reckoning packets in arrival order, and keeps device commands immediate. An intermediate experiment deferred sonar one tick. It lowered P99 but increased the over-budget fraction on both devices, so that revision preserved immediate sonar for the device path. The later [CUDA overlap trial](#live-deadlines-on-cpu-and-cuda) also used the integration interval.

| Variant | Device | Window (s) | RTF | P50 (ms) | P95 (ms) | P99 (ms) | P99.9 (ms) | Maximum (ms) | Over 0.5 ms | Late finishes |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Original | CPU | 60 | 1.00000 | 0.199 | 0.813 | 1.428 | 2.063 | 4.165 | 13.00% | 30.63% |
| Original | CUDA Graph | 60 | 1.00000 | 0.355 | 0.930 | 1.341 | 1.815 | 2.651 | 21.25% | 63.40% |
| Deferred sonar | CUDA Graph | 60 | 0.99999 | 0.359 | 0.764 | 1.054 | 1.485 | 3.404 | 25.82% | 57.54% |
| Deferred sonar | CPU | 60 | 0.99999 | 0.215 | 0.651 | 0.965 | 1.441 | 2.803 | 14.03% | 25.39% |
| Final | CPU | 60 | 1.00000 | 0.200 | 0.779 | 1.211 | 1.726 | 2.843 | 10.44% | 24.33% |
| Final | CUDA Graph | 60 | 1.00000 | 0.353 | 0.904 | 1.329 | 1.850 | 3.509 | 21.66% | 58.35% |
| Final repeat 1 | CPU | 120 | 1.00000 | 0.204 | 0.778 | 1.242 | 1.826 | 3.199 | 10.43% | 24.82% |
| Final repeat 1 | CUDA Graph | 120 | 1.00000 | 0.349 | 0.893 | 1.307 | 1.800 | 3.308 | 21.27% | 54.79% |
| Final repeat 2 | CUDA Graph | 120 | 1.00000 | 0.348 | 0.885 | 1.507 | 2.108 | 4.309 | 21.19% | 57.42% |
| Final repeat 2 | CPU | 120 | 1.00000 | 0.214 | 0.750 | 1.188 | 1.762 | 3.888 | 9.99% | 22.75% |

The final 60 s comparison reduced CPU budget misses. The CUDA change from 21.25% to 21.66% establishes no improvement in that fraction. The two 120 s repeats per device ran CPU, CUDA, CUDA, CPU. Neither device passed the P99 ceiling of 0.5 ms or the strict limit of fewer than 1% computations above budget. The 600 s qualification was held back after repeated deadline failures and duplicate IMU timestamps. A late finish includes accumulated lag even when that individual computation fits in its budget.

The original four firmware trials retained only covariance diagonals. The updated passive observer also checks every element of both 6 by 6 matrices. A separate 4.8.0-dev CPU check examined 771 complete pairs with 0 invalid odometry messages. In this passive run the observed filter output averaged 27.37 Hz after warmup, with a maximum 120 ms gap. Physical sensor calibration, hardware timing and transfer remain unverified.

The first repeat on each device had a continuous 100 Hz ROS clock at the observer. Each second repeat had one 20 ms interval, at 110.4405–110.4605 s on CPU and 110.6105–110.6305 s on CUDA. All four traces contained 240,000 completed physics steps per 120 s window. The observations alone cannot locate the source of these clock gaps. The [individual checks](blue-package.json) include clock continuity, IMU stamp ordering, depth and velocity pairing, command response, shutdown and live timing for each applicable trial.

## Live deadlines on CPU and CUDA

On 16 December 2026, we tested revisions `d4d5b43` and `dbe5c43` on a Ryzen 9 9950X3D and an RTX 5080. Each row covers one 60 s interval with the six-motor `bluerov2_cad` profile, Newton, a 0.5 ms physics step, 400 Hz FCU frames and 100 Hz motor updates. Tests ran sequentially with the renderer off, no spin reserve and `UUV_STAGE_OBSERVATIONS=0`. The order was CPU then CUDA before the change and CUDA then CPU afterwards. The station used dynamic WebSocket commands. The second workload ran the [unchanged application binaries](#unchanged-ros-2-applications-on-local-sitl) and the TCP A50 emulator. Both used local ArduSub SITL. Different closed-loop trials need not produce identical commands.

The CPU path now reuses the fixed Newton kinematics launch while its bindings remain valid. The CUDA path runs the preceding Ping360 fan against its private scene while the next integration is in flight. It still synchronizes every physics step. With the A50 device enabled on CUDA, only the sonar fan moves to the next tick. Sensor timestamps, A50 commands, delivery clocks and the full contact solver are preserved.

![Before and after 2 kHz deadline measurements](blue-deadlines.png)

### Measured live timing

These are the first paired trials. All time columns are in milliseconds. Overruns count computations longer than 0.5 ms. Late finishes also count scheduler delay and lag accumulated from earlier steps. The step rate and real-time factor (RTF) cover the whole interval.

| Load | Device | Code | Steps | Hz | RTF | P50 | P95 | P99 | P99.9 | Max | Overruns | Late |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Station | CPU | Before | 120,000 | 2,000.00 | 1.00000 | 0.202 | 0.636 | 0.962 | 1.431 | 2.867 | 13.126% | 22.22% |
| Station | CPU | After | 120,000 | 2,000.00 | 1.00000 | 0.170 | 0.539 | 0.886 | 1.320 | 2.379 | 7.045% | 14.26% |
| Station | CUDA Graph | Before | 120,001 | 2,000.02 | 1.00001 | 0.345 | 0.736 | 1.011 | 1.506 | 2.989 | 25.641% | 51.14% |
| Station | CUDA Graph | After | 120,000 | 2,000.00 | 1.00000 | 0.337 | 0.696 | 0.977 | 1.421 | 3.806 | 20.459% | 40.67% |
| ROS 2 | CPU | Before | 120,000 | 2,000.00 | 1.00000 | 0.209 | 0.784 | 1.239 | 1.869 | 4.168 | 10.569% | 24.87% |
| ROS 2 | CPU | After | 120,000 | 2,000.00 | 1.00000 | 0.171 | 0.682 | 1.142 | 1.696 | 3.190 | 8.351% | 18.12% |
| ROS 2 | CUDA Graph | Before | 120,000 | 2,000.00 | 1.00000 | 0.355 | 0.912 | 1.357 | 1.919 | 2.989 | 21.933% | 60.14% |
| ROS 2 | CUDA Graph | After | 120,000 | 2,000.00 | 1.00000 | 0.354 | 0.702 | 0.976 | 1.419 | 2.238 | 21.956% | 46.61% |

**Both devices still miss the live deadlines.** Each trial must have P99 at or below 0.5 ms and strictly fewer than 1% of computations above 0.5 ms. The reverse-order CPU application repeat is reported separately below. CUDA Graph with ROS 2 had 26,319 overruns before and 26,347 afterwards. Its P99 decreased, while the overrun fraction did not improve. On the station, the slowest CUDA step rose from 2.989 to 3.806 ms. In the optimized CUDA station run, 94.02% of overruns occurred at one index out of every five. The trace has no phase tags, so this pattern alone cannot identify the cause. No 600 s qualification or physical vehicle trial was conducted.

### Application and sensor checks

The station traces passed `tools.blue_tick_report` with changing PWM, six neutral outputs at shutdown, confirmed disarm and no observed clock or sensor sequence gaps or decode errors. The ROS 2 runs exercised all five control changes, the input interruption and recovery. The observer checked IMU stamps separately from the 100 Hz clock. The two rightmost columns measure seconds from the input interruption.

| Device | Code | Clock gaps | Repeated MAVROS IMU stamps | Paired DVL | Unpaired valid DVL | EKF Hz | Neutral (s) | Disarmed (s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| CPU | Before | 0 | 39 | 762 | 0 | 29.53 | 3.05 | 3.12 |
| CPU | After | 0 | 123 | 755 | 0 | 29.44 | 3.05 | 3.07 |
| CUDA Graph | Before | 0 | 155 | 761 | 0 | 29.41 | 3.01 | 3.45 |
| CUDA Graph | After | 0 | 150 | 761 | 0 | 29.57 | 3.05 | 3.40 |

### Reverse-order CPU application check

The first CPU comparison saw 39 repeated IMU stamps before and 123 after. We repeated both 60 s trials with the optimized revision first, leaving the external binaries, clock configuration and firmware unchanged. Repeated stamps are measured over the full observer session. Timing uses the same 60 s window as above.

| Code | Hz | RTF | P50 (ms) | P95 | P99 | P99.9 | Max | Overruns | Late | Clock gaps | IMU repeats |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| After | 2000.00 | 1.00000 | 0.169 | 0.710 | 1.102 | 1.545 | 3.212 | 9.091% | 18.47% | 0 | 153 |
| Before | 2000.00 | 1.00000 | 0.199 | 0.785 | 1.242 | 1.848 | 3.174 | 10.787% | 25.47% | 0 | 136 |

The optimized build showed more repeated IMU stamps in both CPU comparisons. The differences were 84 and 17, while the baseline itself varied from 39 to 136. The observer saw different IMU values at identical timestamps. Every recorded MAVROS IMU stamp matched a published clock value across all six application sessions. The mechanism remains unresolved. No samples were suppressed or retimed. The 100 Hz simulated clock and the MAVROS output need further investigation before a longer qualification.

### Identical input replay

A separate 30 s replay applied the same 3,000 six-channel PWM rows to all four builds. The timing summary excludes 0.5 s of warmup and covers the physics computation without sensors, wall pacing, rendering or the controller. P50 through maximum are in milliseconds. State comparison covers all 60,000 steps, including contacts.

| Device | Code | Contact steps | P50 | P95 | P99 | P99.9 | Max | Overruns | Steps/s | Compute RTF |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| CPU | Before | 282 | 0.139 | 0.200 | 0.244 | 0.448 | 3.432 | 0.071% | 6,824 | 3.41 |
| CPU | After | 282 | 0.112 | 0.174 | 0.221 | 0.403 | 1.278 | 0.047% | 8,298 | 4.15 |
| CUDA Graph | Before | 289 | 0.302 | 0.354 | 0.401 | 0.485 | 1.380 | 0.080% | 3,201 | 1.60 |
| CUDA Graph | After | 289 | 0.300 | 0.353 | 0.406 | 0.509 | 0.963 | 0.115% | 3,221 | 1.61 |

Within each device, every PWM row and contact flag matched before and after. CPU state, applied loads and controls matched exactly. CUDA position RMSE between revisions was 3.26e-20 m. CUDA angular rates differed by at most 5.10e-18 rad/s. The maximum difference in the applied moment was 1.07e-17 N·m. Standalone GPU P99 changed from 0.401 to 0.406 ms, which gives no evidence of faster standalone GPU integration. These offline runs use no sonar callback.

After optimization, the CPU versus CUDA position RMSE was 2.994 mm, depth RMSE 1.365 mm and attitude RMSE 0.000973 rad. Contact presence differed on 155 ticks. These values compare two simulators. The smooth-motion acceptance thresholds do not apply to this contact trajectory.

See the [timing and replay data](blue-deadlines.json) for exact revisions, step trace hashes, sensor counts and per-device comparisons. Use the [station commands](#repeated-station-runs) with `bluerov2_cad`, 60 seconds and the revisions above. The application workloads use the same external package setup as the earlier 4.8.0-dev runs, with a 60 s window starting 14 s into the step trace.

## Full spatial added inertia on CPU

For an active `hydrodynamic_matrices` profile, `added_mass_feedback` defaults to `"previous_step"`. At setup the CPU runtime checks the largest absolute eigenvalue of the full added inertia relative to the dry root inertia about its center of mass. It rejects values at or above one, with a numerical margin of 1e-12. This conservative bound covers the delayed acceleration feedback in unconstrained motion. It does not guarantee stability for other forces or sudden changes in immersion. Static evaluations with a supplied acceleration are unchanged.

For unconstrained, fully immersed Standard six motion set `hydrodynamic_matrices.added_mass_feedback` to `"coupled"` in a separate profile. Use the CPU MuJoCo or Newton–MuJoCo path with a free root, aligned principal axes, constant `current_world` and the default flat waterline. Leave `current_field` and `free_surface` disabled. Contact, active constraints, partial immersion and a binding force or torque cap cause an error. Disable overlapping diagonal terms and any horizontal memory that would duplicate the matrix added mass. Resident GPU and the optional native CPU fluid backend do not implement this mode.

The runtime assembles current controls, buoyancy, other permitted loads and reaction torque first. A private non-stepping dynamics evaluation gives the free relative COM acceleration a0 and body mobility K. The applied wrench W solves (I + A K) W = f(v) − A a0. Here A denotes the positive added-inertia matrix and f contains its velocity-dependent terms and the matrix damping. The main data advances only once. This handles the acceleration term within the current tick. Velocity and immersion are still evaluated at the current state. Pausing and the initial depth hold suppress the coupled load.

Run `pytest -q tests/test_coupled_added_mass.py tests/test_full_matrix_hydrodynamics.py` in the project environment. For example, a synthetic upward load from 1% excess buoyancy on the standard 10.012 kg assembly with 16 kg added in heave produces about 0.03776 m/s² from the first tick. The delayed response grew to roughly 42.8 m/s² in 15 ticks before the setup check. The injected mass tests the equation only. No measured coefficient, controller accuracy, timing guarantee or operational profile change follows from this check.
