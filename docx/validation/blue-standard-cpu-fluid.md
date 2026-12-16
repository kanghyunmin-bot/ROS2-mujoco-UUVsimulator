# CPU buoyancy and drag for BlueROV2 Standard

The default is unchanged. The optional backend targets one six-thruster `bluerov2_cad` vehicle with Newton's CPU MuJoCo solver at 2,000 Hz. It has no effect on CUDA when unset. Neither option changes the sensor calendar, the waterline resolution or the integration period.

## Reproduce the comparison

After the normal simulator setup, build the optional shared object on Linux with a C++17 compiler and OpenMP. Rebuild after source changes. The default path needs no compiler. Use an unused local output directory for each replay.

```bash
make fluid-cpu
work=$(mktemp -d)
for mode in legacy serial parallel; do
  UUV_FLUID_MODE="$mode" .venv/bin/python -m tools.vehicle_trial run "$work/$mode" \
    --engine newton-mujoco --device cpu --no-cuda-graph --profile bluerov2_cad \
    --scenario entry --seconds 3 --warmup .25
done
```

Use `--scenario partial` or `--scenario floor` for other boundaries. For the 30 s recorded trial, replace the scenario and duration arguments with `--pwm-csv "$PWM_CSV" --seconds 30 --warmup .5` using the same six-channel input in each process. Compare the state, external loads, actuator inputs and PWM arrays in each `trace.npz` separately from execution time. The replay has no sensors or wall pacing. To repeat a live comparison, use the [unchanged application fixture](bluerov2-cad.md#unchanged-ros-2-applications-on-local-sitl) with the [phased calendar](blue-standard-phased.md) and no sensor workers.

- Unset `UUV_FLUID_MODE` or set `legacy` for the existing Python solver.
- `serial` runs both load calculations on the caller in C++.
- `parallel` runs buoyancy and restoring moment on the caller and six-axis linear and quadratic damping on one OpenMP worker. The startup message reports the verified team size. The explicit two-thread region requires an OpenMP runtime that allows that team. It does not pin either thread.
- Remove the setting to return to the existing profile. A missing library, incompatible model or reduced team stops the requested native mode. For a separate wait-policy experiment, set `OMP_WAIT_POLICY=PASSIVE` for that process only. This may save CPU time at the cost of worker wake-up latency.

## Numerical contract

At each step the host samples the current at the inertial center, computes relative velocity, and updates the acceleration history, including pauses, hold release and rewinds. The existing CAD hull method computes the immersed fraction and centroid once from the current pose and surface. Both calculations read a private FP64 snapshot. Their outputs occupy separate fields. The team joins before the host rotates body loads, adds the reaction torque once, and invokes the integrator. The worker never touches the live MuJoCo state. The build disables fast math and multiply-add contraction to preserve the original arithmetic order.

The supported Standard profile has zero added mass, symmetric diagonal damping and a single center of buoyancy. Other profiles, distributed or full-matrix loads, additional restoring terms, residuals, asymmetric damping, state-dependent coefficient scaling and nonzero added mass stay on the existing path with the option unset. These checks concern agreement with the simulator. They do not validate physical coefficients against a vehicle.

## Local evidence

On 16 December 2026 the local trial `fluid-f470329-XhaCCH` compared snapshots based on `f470329` on a Ryzen 9 9950X3D, Newton 1.9.0 and MuJoCo 4.1.0. One instrumented recorded-input run spent 37.58 µs of 114.71 µs per step (32.8%) in the underwater load path. That figure includes current sampling, state preparation, history and motor reaction. The buoyancy and dynamic blocks averaged 8.65 and 10.52 µs respectively. The two independent arithmetic kernels account for only part of these blocks. Shared geometry and current sampling remain on the plant.

Two sensor-free 30 s replays per mode used the same recorded PWM, first in A/B/C order and then C/B/A. A is the existing path, B is compiled serial and C uses two threads. Across 118,000 timed steps per mode after excluding the first 0.5 s per run, mean step times were 115.23, 103.18 and 103.81 µs respectively. The compiled serial path reduced the mean by 10.45% relative to the existing path. Adding a thread did not further reduce it. The unpaced CPU usage was about 100%, 100% and 200% respectively.

All 60,000 steps of each recorded replay, including warm-up and 282 contact steps, agreed bit for bit with the baseline in PWM, external loads and controls, and the recorded state including contact counts. The same comparisons passed for each 6,000-step partial immersion, water entry and floor contact case. Floor contact occurred on 31 steps. These comparisons are between CPU paths on this host.

A separate CUDA graph regression replayed the same PWM on each snapshot twice, in A, updated, updated, A order, without enabling the CPU library. The first before/after comparison failed bitwise equality. The largest absolute component differences were 8.57e-18 in state and 1.20e-17 in external loads. Even repeating the unchanged baseline produced differences of 7.70e-18 and 9.32e-18 respectively. The updated snapshot also differed across repeats. Across all six pairings, the largest position difference on any axis was 1.33e-19 m or less. Time, contact counts, PWM and actuator controls were identical in all four traces. The differences are on the scale of same-version variability. Their cause was not isolated. No CPU versus GPU equivalence is inferred.

### Closed loop with simulated sensors

The order was A1, B1, C1, C2, B2, A2. Each run used the phased CPU calendar, local ArduSub SITL, Zenoh, the same ROS 2 Humble application files, no viewer, no affinity overrides and no extra spin at the step boundary. Both sensor workers were off. Each 60 s window after 14 s of warm-up had 120,000 completed ticks (2,000 Hz, real-time factor 1.000), 6,000 clock samples and 600 DVL messages. All ten functional checks passed on each run. No run was excluded.

Each row pools the raw ticks from two runs. Times are in milliseconds. Over counts steps that took more than 0.5 ms. Late counts finishes after the original deadline, including delayed starts, without resetting the clock after a stall.

| Mode | P50 | P95 | P99 | P99.9 | Max | Over | Late |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| A, existing | 0.179 | 0.395 | 0.479 | 0.848 | 1.418 | 2,006 (0.836%) | 5,249 (2.187%) |
| B, serial C++ | 0.165 | 0.387 | 0.475 | 0.787 | 1.099 | 1,981 (0.825%) | 4,447 (1.853%) |
| C, two threads | 0.166 | 0.386 | 0.483 | 0.793 | 1.643 | 2,042 (0.851%) | 4,705 (1.960%) |

The individual overrun rates were 1.182% and 0.490% for A, 0.796% and 0.855% for B, and 0.912% and 0.790% for C. The order between B and C reversed on the second pass. Neither repeat of any mode met the original late-finish target below 1%. The large difference between A1 and A2 limits conclusions from the pooled results.

For 45 s within A2, B2, C1 and C2, simulator process CPU use was 43.7%, 41.6%, 141.6% and 142.3% respectively, with 100% representing one logical CPU. The additional worker used almost a full logical CPU with the host's default OpenMP wait policy. Two further runs of C with `OMP_WAIT_POLICY=PASSIVE` each passed the ten functional checks at 2,000 Hz. Their pooled P99 was 0.518 ms, with 2,719 overruns (1.133%) and 6,437 original late finishes (2.682%) in 240,000 steps. CPU use in the second run was 45.4%. The separate CPU sampler failed on the first run. Both step traces are included. The wait-policy tests ran after the main series, so interpret the comparison as exploratory.

Keep the standard path as the default. For a local performance experiment, try the compiled serial mode first. These short runs establish no repeatable benefit from a second thread on this hull. Neither thread count improves the physical model.
