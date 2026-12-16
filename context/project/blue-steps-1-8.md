# BlueROV2 Standard | STEP 1–8 handoff

Decision date 2026-12-16. Start from `feature/simulator-only` at `76362a8214a80e732360fa8303c4fb921f9b7c71` or a verified descendant. The measured code is `dbe5c43`. Commit `76362a8` adds the results. Check [status](status.md) for the current step and [architecture](architecture.md) for implementation details. This is the execution order for the next session. Older numbered experiments use different numbering.

## End state

Run the **same KMU26 application executables and original EKF YAML** against a six-T200 BlueROV2 Standard in local ArduSub SITL on CPU or CUDA. Demonstrate command, feedback, timing, failure recovery and reproducible installation per supported configuration. Keep application artifacts read-only. Record endpoint, topic remap, simulated clock and launch differences. A changed executable, estimator setting or command fallback makes a separate experiment. The evidence applies only to the tested software graph. Physical Pixhawk behavior, real sensor transfer and Sim2Real accuracy remain unverified.

Limit new work to Standard six. Preserve the old profiles, direct MuJoCo, ROS 2 adapters, existing import and calibration flows, and user entry points. Local simulation only. Defer physical trials (STEP 9), other vehicles and the extra UT27 paper campaign. STEP 5 below is in scope.

## Target architecture and ownership

```text
Select one command path per live session
  Package test  Joy -> unchanged joy2mavros -> external MAVROS --+
  Web station   controls -> Zenoh -> managed MAVSDK ------------+--> MAVLink
                                                                    |
                                                ArduSub SITL on host CPU
                                              servo PWM |  ^ simulated state
                                               JSON/UDP v  | JSON/UDP
                            6 x T200 -> shared BlueROV2 6-DoF plant -> sensor models
                                        | CPU Newton SolverMuJoCo
                                        | CUDA Newton + MJWarp / Warp + CUDA Graph
                                        |
                      +-----------------+-------------------------------+
                      |                                                 |
             private display frames                       modeled measurements + clock
             passive MuJoCo Viewer                        Zenoh -> instruments / adapters
             optional remote Viser 3D                     A50 TCP -> original driver

  Bar30 -> stamped pressure -> pressure bridge -> /depth/pose       --+
  A50 driver -> velocity bridge -> /dvl/twist                       --+-> original EKF
  SITL -> MAVLink -> MAVROS -> /mavros/imu/data                     --+   -> /odometry/filtered

Offline only  model + vehicle metadata + bags -> audit -> generated package
              -> training -> frozen candidate -> independent replay -> review
```

- One plant owns simulation time. Use `bluerov2_cad`, `newton-mujoco`, a 0.5 ms physics step, 400 Hz FCU frames and 100 Hz motor updates. Keep frames, mass, buoyancy, six-channel mapping, hydrodynamics, contact geometry and sensor capture times equivalent across devices. Retain `bluerov2_cad_fine` as a separate opt-in study. The host runs SITL even with CUDA. See [runtime and device boundaries](architecture.md) and [station settings](../../docx/validation/bluerov2-cad.md#live-deadlines-on-cpu-and-cuda).
- Select one command owner. The external Humble graph uses the original joystick application. Disable direct commands and competing radio input for the outage test. The adapter is read-only. No truth input to the filter. Verify a single clock publisher and one transform owner per frame. The web station uses its own MAVSDK session. See [control](../../docx/communication.md#viser) and [sensor wiring](../../docx/communication.md#local-package-checks).
- The native viewer consumes private frames and may skip frames. It cannot step or command the vehicle. The web page owns station controls and instruments. Keep Viser optional and support display-free operation. Preserve [offline model import](../../docx/vehicle-lab.md) without writing fitted parameters into the live profile.

## Starting evidence

The [60 s comparison](../../docx/validation/bluerov2-cad.md#measured-live-timing) used the regular CAD profile, no renderer, zero spin, immediate observations and a Ryzen 9 9950X3D with RTX 5080. Each measured window below averaged 2,000 Hz and RTF 1.000. The older [600 s CFD CPU run](../../docx/communication.md#cpu-qualification) cannot qualify this CAD and application matrix.

| Workload after optimization | Compute P99 (ms) | Compute over 0.5 ms | Late finish | Deadline |
| --- | ---: | ---: | ---: | --- |
| Station CPU | 0.886 | 7.045% | 14.26% | Fail |
| Station CUDA Graph | 0.977 | 20.459% | 40.67% | Fail |
| External ROS 2 CPU | 1.142 | 8.351% | 18.12% | Fail |
| External ROS 2 CUDA Graph | 0.976 | 21.956% | 46.61% | Fail |

The [application observers](../../docx/validation/bluerov2-cad.md#application-and-sensor-checks) counted 123 CPU and 150 CUDA duplicate fused IMU stamps over the full first sessions. Earlier 120 s repeats saw occasional 20 ms clock intervals. The current [offline replay](../../docx/validation/bluerov2-cad.md#identical-input-replay) measures a different workload. Maintain separate outcomes for functionality, timing, numerical consistency, physical accuracy and deployment.

## Execution and acceptance

Work in numerical order. Start each step with its current evidence, reproduce any defect, add a regression test, make one bounded change and rerun the matching cases. Check CPU first, then actual CUDA, then reverse the order for repeat measurements. Run timing jobs serially. Close each step with commands, inputs, raw evidence, residuals, a verdict and the next action in [status](status.md). Use **PASS**, **FAIL**, **BLOCKED** or **NOT RUN** per case. Preserve a failed target even when functionality passes. Fix regressions or isolate the change before moving on. If an external prerequisite or unresolved performance limit remains, record it and continue only the independent work in order. Do not declare dependent cases passed.

### STEP 1 — Reduce live CPU and CUDA jitter

1. Reproduce the two workloads above separately. Start with a 60 s dynamic station per device, then the external 4.8.0-dev application loop with the same 60 s scoring window after 14 s. Verify the running revision. [The station harness](../../tools/qualify_station.sh) archives a commit and defaults to CFD, so specify the CAD profile. Use a clearly identified local snapshot harness for uncommitted candidates. Never label an archived HEAD as the working changes.
2. Instrument the actual control phase, FCU exchange, sensor capture and publication, solver, host transfers and scheduling separately. Inspect `sim/runtime/runner_step_setup.py`, `physics/newton_mujoco_step.py`, `physics/newton_cuda_step.py` and `bridge/zenoh_sensors.py` under `uuv_mujoco/`. Retain the CPU cache fallback and CUDA synchronization. The modulo-five concentration is a clue only. Remove instrumentation for final timings. Compare staged delivery separately and measure capture-to-delivery latency.
3. Record P50/P95/P99/P99.9/max, computation overruns, late finishes, lag, Hz, RTF and sequence gaps. Keep sensors, solver fidelity and control rates enabled. Check matched 30 s PWM replay before and after, including contact flags. Use [tick analysis](../../tools/blue_tick_report.py) for the station and [application reports](../../tools/blue_package_report.py) plus step traces for ROS 2.

**Pass per live trial** when average rate reaches 2,000 Hz, RTF is 0.99–1.01, compute P99 is at most 0.5 ms and strictly fewer than 1% of computations exceed 0.5 ms. Require valid movement, no unexplained clock or sensor gaps or decode errors, six neutral outputs and confirmed disarm. Report scheduled lateness separately. These are project targets. Passing one run does not guarantee hard real time.

### STEP 2 — Qualify firmware and sensor combinations

Use the [firmware matrix](../../docx/validation/bluerov2-cad.md#two-firmware-builds-and-two-devices) and [frame checker](../../tools/blue_package.py). Pin ArduSub 4.8.0-dev `6271e15b` and 4.5.7 `30257f01`, each on CPU and CUDA Graph. Use fresh state, the matching defaults, full parameter export and binary hashes. Check frame 1, functions 33–38 in order, motor direction independently, mount, units, rates, validity and time source. Reject Heavy or incomplete mappings before command injection.

Test Bar30 capture stamps in absolute Pa, A50 TCP velocity, loss and reacquisition, one FRD-to-FLU transform, fused IMU via MAVROS and the separate Ping360 stream. Exercise neutral, four axes, interruption, recovery and final disarm. With competing radio input suppressed, 4.8 returned to neutral in 3.02 s. The tested 4.5.7 SITL held its last command for the 4.8 s outage. Preserve that negative case and distinguish firmware behavior from any proposed external mitigation.

**Pass** only the combinations with verified mapping, valid data, expected motion, timeout response, recovery and final neutral/disarm. Record unsupported combinations explicitly. The 4.5.7 outage remains a failure until demonstrated otherwise. Do not infer board support from a simulator version.

### STEP 3 — Prove unchanged applications and sustained operation

Start from [the existing external tests](../../docx/validation/bluerov2-cad.md#unchanged-ros-2-applications-on-local-sitl). Verify executable and configuration hashes before and after. Use isolated Humble, Fast DDS localhost and stock MAVROS 2.17.0 with the documented launch files. Keep Jazzy compatibility tests separate. The full overlay previously crashed during plugin loading. Record the missing `vision_position_delta` plugin as untested. The original EKF does not consume it.

Trace the simulated 100 Hz clock, FCU message times, MAVROS timestamps, adapter receipt and EKF output together. Count zero, duplicate, backward and missed stamps per epoch. Investigate different IMU values at identical stamps without dropping or re-stamping samples. Distinguish A50 processing stamps from capture timestamps. Use the passive [probe](../../ros2/blue_package_probe.py) and independently verify command ownership. Recheck each EKF input by controlled removal and recovery. Inspect finite state and full covariance, approximately 30 Hz filtered odometry, expected signed responses and no truth subscription.

**Pass** supported cases only after the short checks are stable, two 120 s repeats and a 600 s measured window per device with sustained command and sensor coverage. Allow warmup and shutdown time outside the window. Verify zero unexplained clock gaps, invalid data or time regressions, resolve duplicate fused stamps, and confirm neutral/disarm. Monitor CPU, GPU, memory growth, disk and errors. Run the station separately. Apply STEP 1 timing criteria independently and report time or dependency failures even if the loop runs.

### STEP 4 — Validate physics, model import and calibration

Keep the installed profile unchanged. Exercise the [vehicle workflow](../../docx/vehicle-lab.md#bluerov2-onboard-preset) with Standard CAD, motor geometry, required metadata and audited bag topics. Verify package generation, missing-data diagnostics, CPU fitting, optional CUDA screening with CPU verification, saved replay and input hashes. Preserve CAD collision proxies and sealed displacement. Recheck equilibrium, waterline crossings, restoring torque, signed drag, added mass, inertia, energy, timestep sensitivity and contacts. Keep unknown trim, tether, displacement and inertia explicit.

Freeze selection on training data. Re-run [30 s regressions](../../docx/validation/bluerov2-cad.md#thirty-second-replay-with-a-frozen-fit) and the [motion audit](../../tools/blue_motion_audit.py) with matching masks, frame alignment, density assumptions, source hashes and coverage. Report per-run RMSE, signed simulation-minus-measurement bias, absolute P95 and residual plots. Pooled yaw improved from 0.78102 to 0.71134 rad and depth from 0.41100 to 0.37322 m. Yaw-rate RMSE rose 1.29%. Recheck 7 m depth and serpentine yaw. Four-topic bags do not supply measured RPM or horizontal position. Motion-capture origin remains uncertain.

**Pass the workflow** when a fresh run reproduces the frozen evaluation and reports both improvements and regressions. **Candidate promotion remains blocked** without independent evidence, preset acceptance limits and authorization. Keep the nine previously studied records separate from new holdouts.

### STEP 5 — Measure the Viewer and web station together

Repeat [station checks](../../docx/communication.md#viser) with the same CAD profile in display-free, native Viewer plus Instruments and optional Viser modes. Compare both devices at fixed display settings and command schedules. Measure frame rate, drops, latency, process memory, GPU memory and STEP 1 timing. Identify virtual X11, software WebGL and actual remote arrangements separately.

**Pass** when eight stick directions and ten motions work on each supported device, only one process advances physics, closing or slowing the viewer leaves browser control and telemetry working, and sensor sequencing, neutral and disarm still pass. Report timing per mode and capture real screenshots for UI changes. Preserve `make blue`, `make blue DEVICE=cuda GRAPH=1`, `make blue ARGS="--viewer none"`, `make blue ARGS="--viewer viser"` and legacy `make viser` with its CFD default.

### STEP 6 — Verify numerical agreement and CUDA scaling

Use [paired inputs](../../docx/validation/bluerov2-cad.md#matched-replay-and-motion-reference) and [prespecified tolerances](../../docx/validation/ut27-data/numeric-gates.json). Check hashes, seeds, timestep, voltage, initial state and identical final ESC commands. Separate smooth motion, waterline and contacts. The standard 30 s trace includes 155 different contact flags across 60,000 steps and 2.994 mm position RMSE. Do not apply smooth-motion tolerances to that trajectory.

Compare serial CPU and CUDA at 1, 8 and 32 worlds before larger batches. Existing [CPU](../../docx/validation/vehicle-worlds-cpu.md) and [CUDA](../../docx/validation/vehicle-worlds.md) tools use `bluerov2_cfd`. Preserve that baseline. For a CAD claim add and verify matched profile support on both paths. Align command generation and host transfer timing boundaries. Report per-world errors, steps/s, memory, determinism and reset isolation, including contacts separately. Batch worlds exclude live controllers.

**Pass** matching smooth cases under existing gates and verify unaffected worlds against a no-reset control. Record contact deltas, unsupported resets, missing poses or unmeasured stages separately. Never use aggregate steps/s as evidence of single-vehicle closed-loop latency.

### STEP 7 — Compare platforms on matched work

Keep the [reduced feedback replay](../../docx/validation/feedback-replay.md) as a reproducibility check. Its rigid body and differing process scopes cannot rank complete platforms. For UUV-SIM, Isaac Sim, Gazebo and Stonefish, compare common-model replay first, then matched full SITL, sensors and display modes where feasible. Keep native underwater-model accuracy versus measured data separate. Reuse existing isolated environments. Preserve the IsaacLab checkout.

**Pass a comparison** only when the manifest matches geometry, inputs, integration step, sensor cadence, control, warmup, duration, repetitions and display workload. Use the same process-tree or container boundaries and GPU accounting. Record startup, RTF, percentiles, CPU, RAM, GPU and VRAM with repeated runs. Label mismatches and missing backends incomparable. Publish no ratios from historical RSS, whole-board VRAM or different controller workloads. This is an engineering check only.

### STEP 8 — Reproduce installation and delivery

Follow [setup targets](../../Makefile) in a fresh isolated checkout or environment for each supported path. Preserve the shared installation. Test base CPU with CUDA unavailable, optional CUDA on real hardware, a local ArduSub build, station and optional Viser, the Jazzy adapter and the separate Humble application graph. Include external prerequisites, launch order, pinned versions, model data, troubleshooting, example commands and rollback. Avoid machine-specific absolute paths in distributed artifacts.

**Pass** after clean installation, smoke launch, control and shutdown, targeted regressions, `make test`, `make test-jazzy`, `make agent-verify`, `make docs-check BASE=<actual-base>` and applicable earlier live gates. Report skips and supported combinations. Provide release notes, exact artifact digests and a reproducible run manifest. Keep raw logs and datasets local. Commit, push the intended simulator branch or publish only with applicable authorization, then verify the remote revision and CI for any publication.

## Checkpoint and final report

Use a new output directory per run. Record revision and working diff hash, environment, commands, input hashes, warmup, units, score interval, results, failures and recovery. For interrupted work check the owning process, logs and complete interval before resuming. Preserve prior data. Use [repository automation](automation.md) and refresh `make agent-handoff` and `make agent-report KIND=handoff` after updating the shared status. Resume the earliest incomplete dependency after an interruption. Re-run affected earlier gates if a later change alters their assumptions.

Report implemented and remaining items per step, current revision, matched before/after timing, RMSE, signed residuals, key plots and limitations. Separate failures from missing evidence. Use evidenced cases instead of an estimated completion percentage.
