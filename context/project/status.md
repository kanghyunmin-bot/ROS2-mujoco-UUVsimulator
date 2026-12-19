# Project status

Handoff reviewed at `76362a8` on 16 December 2026. The Ping360 worker comparison uses `ec18ac6` as the baseline. Run `make agent-status` and inspect Git before using this summary. The agent state file is local and may be newer than this shared document. Update this page when a task changes priorities, design decisions or validated results, and link evidence rather than copying machine-generated histories.

## Goal and current state

Follow the [execution plan](blue-steps-1-8.md). The journal below supersedes the starting evidence and original priority list. All trials target Standard six on localhost. Physical equipment, other vehicles and the paper campaign remain deferred.

## Matched Standard-six open-loop regression

18 December 2026. The [matched DFKI comparison](../../docx/validation/bluerov2-cad.md#matched-standard-six-open-loop-regression) used the same six held motor forces and fitting budget on UT27 and Stonefish 1.5. At five seconds the fitted CAD and Stonefish attitude errors were 26.43 and 17.53 degrees across 12 starts. Only six starts reached 30 seconds in both models. The surface-drag control reduced five-second attitude error to 21.65 degrees, with a small increase in slow yaw-rate error. The previously examined serpentine recording is regression evidence only. The accuracy and contact targets remain open. `tools.blue_open_loop` verifies a completed archive and can export a separate CAD profile. No fitted profile is enabled by default.

Pausing either CPU engine now preserves the optional horizontal water state and its timestamp until physics advances again. The two-frame pause test compares restart motion with continuous motion and still rejects a repeated advancing timestamp.

## DFKI tracking start

18 December 2026. The standalone [tracking start](../../docx/validation/bluerov2-cad.md#dfki-tracking-start) can preserve measured horizontal position and world velocity, then verify the released joint against the source at time zero. This requires a registered tracker frame and a matching tracked point. The original replay and calibration defaults are unchanged.

## Passive body resistance for offline studies

18 December 2026. The [CPU body transfer option](../../docx/validation/bluerov2-cad.md#passive-body-resistance-on-cpu) accepts symmetric nonnegative resistance and power-neutral velocity couplings. The original two-coefficient law is unchanged. The operator supplies an experiment-specific object. No profile is activated, and no live or physical accuracy claim follows from the energy tests.

## Coupled added inertia on CPU

On 18 December 2026 the [full-matrix CPU path](../../docx/validation/bluerov2-cad.md#full-spatial-added-inertia-on-cpu) gained an explicit coupled option for free, fully immersed Standard six operation. The previous-step mode now checks the complete inertia spectrum. Synthetic heave, oblique coupling and reversed six-channel commands exercise the response on MuJoCo and Newton–MuJoCo. See `tests/test_coupled_added_mass.py` for the closed-form and rejection cases. No shipped profile enables this option. Vehicle-specific identification, contact coupling and end-to-end timing remain open.

## Recorded actuator voltage

18 December 2026. [Past-only voltage sampling](../../docx/validation/bluerov2-cad.md#voltage-sampling-for-recorded-motion) is optional. Set a positive maximum sample age to reject missing or stale input. Existing replays retain linear time interpolation. Sensor timing and the force calibration remain separate checks.

## Replay time base

18 December 2026. [Fixed-rate JSON sensor replay](../../docx/communication.md#fixed-rate-json-sensor-replay) can use an independently known controller cadence. A 401 Hz nominal header on a 400 Hz schedule biases time by 137 ms in 55 s. The opt-in check covers archived Standard-six counts and an in-memory immediate reply path. This is separate from CPU deadlines and physical trajectory accuracy.

## Scheduling follow-up

17 December 2026. [Balanced CPU scheduling](../../docx/validation/blue-standard-phased.md#balanced-cpu-calendar) is opt-in for Standard six. On local 4.8.0-dev inline, two 60 s runs per version reduced paired over-budget counts on the combined release from 450 to 91 of 12,000. Overall original-grid late finishes fell from 3,889 to 1,624 of 240,000. Both candidate runs met the short-window targets. Combined releases alone still finished late 1.40% of the time. Retain existing defaults and check the remaining model-slot tail before broader use. Local key `cadence-59caa4f-ZbcHNM`.

17 December 2026. An opt-in [controller process](../../docx/validation/blue-standard-phased.md#controller-process) uses the same ArduSub adapter with 4.8.0-dev and 4.5.7 on Standard six. The default remains inline. Identical input yielded identical 6,000-step state and load records, 1,200 JSON packets and 809 observation records. The 4.8 traced final run lowered plant thread CPU cost on feedback ticks, but 1,245 of 120,000 steps finished late against the original grid. A common boot clock removed the observed 4.5.7 IMU stamp failures. The 4.5.7 interruption still failed. Keep the builds and timing modes separate.

17 December 2026. [400 Hz sensor preparation](../../docx/validation/blue-standard-phased.md#400-hz-sensor-preparation) fell from 122.6 to 107.3 µs on average with same-capture IMU batching and simpler mount operations. Fixed-input replay agreed. The full feedback tick P99 increased from 606.1 to 672.7 µs. Investigate intermittent slot 10 delays separately. One untraced recording per version missed the source stamp for the last fused IMU sample outside the window. No timing policy or rate change. Local key `sensor-274a9b8-pomPAn`.

16 December 2026. [CPU buoyancy and drag](../../docx/validation/blue-standard-cpu-fluid.md) adds optional single-thread and two-thread FP64 paths for BlueROV2 Standard CAD on Newton MuJoCo CPU. On the phased calendar, two 60 s Humble trials per mode gave original late-finish rates of 2.187% (existing), 1.853% (serial C++) and 1.960% (OpenMP). The second thread used about one additional logical CPU with the default wait policy. Keep the existing default. No accuracy claim beyond same-input simulation agreement. Local key `fluid-f470329-XhaCCH`.

16 December 2026. The optional [phased CPU calendar](../../docx/validation/blue-standard-phased.md) separates the 100 Hz capture, acoustic queries, A50 model and output on four ticks before the next feedback release. Two baseline and two final phased Humble runs from `96b2ed3` showed 5.560% and 1.088% aggregate compute overruns. The phased calendar sends Ping360 three ticks after capture. The adapter probe matched the original send ticks of all observed IMU, Bar30 and A50 packets. Ping360 receipt P99 from the feedback tick rose from 1.198 to 2.036 ms. Original-deadline misses remained above 1%. Keep the existing defaults. Physical integration and paper validation remain deferred. Evidence key `phased-96b2ed3-ZcnurR`.

16 December 2026. The optional [A50 DVL worker](../../docx/validation/blue-standard-dvl-worker.md) extends static CPU scheduling at baseline `6317c8c`. The plant waited on almost every regular sample. Keep both sensor workers off by default. Same-tick measurements and all ten Humble functional checks passed in the matched runs, but the deadline targets remain open. Evidence key `dvl-6317c8c-m38hdC`.

16 December 2026. The optional [Ping360 worker](../../docx/validation/blue-standard-threading.md) reduced CPU Humble over-budget steps in two matched 60 s pairs. Both worker runs exceeded the per-tick limits. Keep the Ping360 worker disabled by default. This earlier trial kept A50 on the plant path. Evidence key `worker-ec18ac6-Ttk9B5`. No changes to physics, rates, OS policy or CUDA.

16 December 2026. The [cyclic scheduling comparison](../../docx/validation/blue-standard-scheduling.md) records the implementation, matched 60 s windows, failures and recovery path. Local evidence key `schedule-1d8590c-0PeQjT`. The original simulator gates remain the default. Shadow checks table alignment. Static preserves delivery policy. Split moves only CPU sonar with the emulated A50 and increased measured Ping360 receipt age. A separate process-affinity trial improved start delay on this host but missed the deadline limit. No automatic device change, persistent OS settings or new qualification claims. Check complete recordings as well as matched windows before promoting a mode.

## Qualification journal

Base `76362a8`. Local evidence key `blue-s1-76362a8-VR85aJ` under the Ubuntu experiment root. The initial tree, patch, untracked plan and raw runs are retained outside Git.

- 2026-12-16 03:53 UTC | STEP 1 in progress. Verified 14 hashes and remote base. The first CPU station timed out waiting for a heartbeat at 10 s. A fresh retry passed functional checks, 2,000 Hz, RTF 1, P99 0.618 ms, 1.949% over budget (FAIL). Running CUDA then the separate 4.8 application pair with `base.sh` (PID 27858, `base2.log`). Diagnostics queued in `diagnose.sh`.

- 2026-12-16 03:57 UTC | STEP 1 baseline complete. CUDA Graph station functionality PASS, P99 0.757 ms, 15.026% over. Humble 4.8 CPU/CUDA P99 0.840/0.849 ms, 6.161/16.321% over. All four windows 2,000 Hz, RTF 1, deadlines FAIL. Clock gaps 0/0, fused IMU duplicates 135/47. Next isolate inclusive costs and staged observation latency.

- 2026-12-16 04:06 UTC | STEP 1 diagnostic and candidate. Instrumented CUDA stream wait median 240.7 µs, FCU feed 173.7 µs, overlapping costs cannot be summed. Deferred observation increased median capture-to-receipt latency by 0.33–0.43 ms for IMU, A50 and pressure. Keep immediate delivery. A missing Git revision in the first snapshot replay was corrected with a private index. Both 30 s comparisons reproduced 2.994 mm position RMSE and 155 contact differences across devices, zero contact differences within device. Cold-start timeout regression reproduced then fixed, 84 focused tests and 5,000 seeded IMU checks passed. Candidate manifest bbe69320, running reversed live pairs in `next1.log` (PID 38099).

- 2026-12-16 04:10 UTC | STEP 1 closed with [timing evidence](../../docx/validation/blue-standard-timing.md). Post-change station functionality PASS. Timing FAIL on all four workloads. Application CPU P99 increased by 0.012 ms and duplicate stamps remain unresolved. No claim of a general speedup. Proceed to STEP 2 with independent firmware and dropout tests.

- 2026-12-16 04:10 UTC | STEP 2 running local 4.8 then 4.5.7 CPU/CUDA. Use matrix.sh and fixture logs. The loss snapshot returns no acoustic beams for simulation seconds 48–50. Original driver, EKF, direction settings and commands retained.

- 2026-12-16 04:15 UTC | STEP 2 complete. See the [matrix](../../docx/validation/blue-standard-timing.md#firmware-and-simulated-sensor-failures). 4.8 CPU/CUDA outage PASS, 4.5.7 CPU/CUDA FAIL, last command held through the 4.84 s interruption. A50 invalid reports 20/20/21/21 with successful recovery and zero invalid twists. Extra loss outside the injected interval on 4.5.7. No clock or Ping360 sequence gaps. STEP 3 limited to 4.8. Compare original NONE timing with a launch-only FCU stamp experiment, keeping the executable and EKF hashes.

- 2026-12-16 04:18 UTC | STEP 3 short checks. With original NONE, 102/127 fused repeats on 4.8 CPU/CUDA despite strictly increasing FCU stamps. Launch-only PASSTHROUGH delivered 3,163/3,143 exact FCU matches, zero repeats and no clock gaps. FCU versus observed clock offsets reached 563/586 ms. Three paired EKF interventions in the isolated ablation fixture completed. Running two 120 s trials per device in opposite order via repeats.sh with resources and traces.

- 2026-12-16 04:29 UTC | STEP 3, two 120 s runs per device checked with the 4.8 boot-time overlay. Sustained input, receipt clocks, FCU matching, finite filter state, final neutral and disarm checked. Running sequential 600 s windows with 14 s warmup, 12 s shutdown margin in long.sh. See long.log and long.pid. Plant timing is scored separately.

- 2026-12-16 04:50 UTC | STEP 3 original 600 s runs retained as failures. Observed 1 ns clock drift and falling EKF frequency. The ArduSub JSON backend truncates fractional microseconds in each addition. Reproduction from a 2 kHz double clock gave 172.221 ms loss at 600 s. Testing UUV_SITL_TICK_CLOCK=1 before sensor capture with the original executable hashes. See recheck3.log and recheck3.pid.

- 2026-12-16 05:02 UTC | STEP 3 clock repeat D CPU. Found one final fused stamp at 140.754 s without its raw callback. Last observed source was 140.734 s. The criterion flagged the full trace including shutdown. Check the actual [14,134) interval independently and repeat CPU for full-session evidence. Earlier C CPU and C/D CUDA passed.

- 2026-12-16 05:04 UTC | STEP 3 clock repeats. Two 120 s runs per device passed full-session matching (C CPU/CUDA, D CUDA, E CPU). D CPU had one unpaired last sample 6.754 s after scoring ended. Retained the run and repeated it. Starting 600 s per device with the same source hashes, finish3.log and finish3.pid.

- 2026-12-16 05:15 UTC | STEP 3 CPU 600 s. PASS 60,000 exact clock ticks, no skipped Ping360 sequence, 30,692/30,692 paired FCU stamps in the full capture, 29.89 Hz filtered output, final neutral and disarm. Before the clock fix the filter averaged 19.71 Hz. Computation FAIL with P99 0.639 ms and 5.724% over. CUDA is active.

- 2026-12-16 05:28 UTC | STEP 3 closed. [Sustained results](../../docx/validation/blue-standard-timing.md#unchanged-applications-over-120-and-600-seconds) include all failures and corrected repeats. Clock, FCU matching, independent input effects, closure and disarm PASS on 4.8 with the launch override and tick clock. CUDA 600 s EKF 29.79 Hz, P99 0.618 ms. Timing FAIL. Velocity availability limited by bridge filtering, 12.08/9.32 s maximum gaps, per-sample reasons unresolved. A standalone 50 s CPU rerun of the packaged fixture passed integrity checks. STEP 4 running in step4.sh, input fingerprints, onboard CPU fit, CUDA screening and CPU verification followed by separate CAD horizon tests. Candidate deployment remains blocked.

- 2026-12-16 05:32 UTC | STEP 4 passive model. Fresh shrouded CAD export, six attachment positions and axes agree between pool and DFKI. 130 focused tests passed, then two checks for geometry and paired grids. Live profile has zero diagonal added mass. One-second unforced decay 0.872 to 0.102 J. 0.50 versus 0.25 ms position RMSE 0.046 mm in decay, 0.165 mm at water entry and 0.879 mm at floor contact. CPU 29-profile training frozen at z0.25_b-0.005_v1.1. Command trace in calibration/commands.log.

- 2026-12-16 05:35 UTC | STEP 4 input and onboard replay. Verified all nine DB3 digests, four streams per recording and 63 source digests. CPU and CUDA training with CPU confirmation finished. Replay of 7m matched the respective saved outputs. Depth residuals and motion exports matched. Running the separate CAD regression with training-only selection.

- 2026-12-16 05:40 UTC | STEP 4 PASS for the [reused calibration workflow](../../docx/validation/blue-standard-calibration.md). Both onboard paths produced identical tables. The CAD horizon fit chose joint-b+0.0050 on 135 training windows. Recomputed signed metrics and motion windows agree with earlier values within 1e-10. Corrected an aggregation-only GPU filename assumption to read gpu-freeze.json. Depth errors rose on 7m and yaw errors on serpentine. Promotion BLOCKED. STEP 5 collecting instrumented display baselines and motion checks on private X11 and local software WebGL.

- 2026-12-16 05:46 UTC | STEP 5 original display baseline. Virtual X11 and local Chromium with software WebGL. The native windows skipped 34 CPU and 36 CUDA frame stamps over the observed 60 s intervals. Eight directions, ten motions, neutral and disarm on each path. Confirmed control with SIGSTOP only on the owned viewer, new browser control and telemetry after closing the window. Regression reproduced with jittered synthetic polling, now 14 viewer/display tests pass. Testing the bounded scheduler, idle waits and chart allocation changes with screenB.

- 2026-12-16 05:53 UTC | STEP 5 native retest PASS with the same 60 s motion schedule. Frame skips 34 to 0 CPU and 36 to 0 CUDA, 1,500 distinct synchronizations on each corrected path. Step-start to viewer-sync P99 42.61 to 13.57 ms CPU and 42.88 to 13.64 ms CUDA. Browser steering and neutral tested after viewer closure. Computation deadlines FAIL. Rechecking Viser with and without optional visual-only clustering on SwiftShader.

- 2026-12-16 05:58 UTC | STEP 5 [display checks](../../docx/validation/blue-standard-display.md) complete. PASS all twelve 60 s checks including the optional compact view. Native skipped frames 34/36 to 0/0. Local software WebGL draw batches increased with the 138,714-triangle viewer-only option. Timing FAIL, network and hardware display cost NOT RUN. STEP 6 starting serial matched single-world tests in pair6.sh, including 60 s decay, water entry and contact before scaling.

- 2026-12-16 06:01 UTC | STEP 6 single world PASS for decay at 1, 3, 5, 10, 60 s and cycle through 10 s. Report entry, partial immersion and floor separately. CAD batch uses common precomputed targets. First 8-world CUDA repeat differed from its control in world 5 by up to 1.1e-8 rad/s. Bit equality FAIL. Testing all 1, 8, 32 endpoints, reset and fresh controls with the existing numerical criteria. See scale6 and scale-extra logs.

- 2026-12-16 06:03 UTC | STEP 6 [numerical report](../../docx/validation/blue-standard-worlds.md). PASS numerical repeat and peer isolation at 8 and 32 worlds including a fresh 997-tick control. Bitwise repeatability FAIL on CUDA at 8 and 32. 23 focused tests passed. The two 32-world CUDA runs delivered 119,876 and 119,793 aggregate steps/s including final readback. No contact reset or closed-loop throughput claim. STEP 7 starting the existing reduced Standard feedback replay across four backends, retaining all separate omissions.

- 2026-12-16 06:10 UTC | STEP 7 reduced replay PASS, [full comparison unavailable](../../docx/validation/blue-standard-platforms.md). Three timed repeats matched every baseline output in each of four engines. STEP 8 starts with isolated CPU and CUDA installs and a separate SITL build.

- 2026-12-16 06:13 UTC | STEP 8 fresh CPU and GPU installs, pip check, 2,000 headless steps and separate 6271e15b SITL build passed. Different binary digest, so the original hash-pinned fixture stays separate. Fresh CPU control and eight Jazzy topics observed. The external window closer lacked Xlib in the station environment. Use the observer environment for that helper and SIGTERM to stop the background adapter. Retrying after fresh CUDA and both Humble smokes.

- 2026-12-16 06:18 UTC | STEP 8 clean smoke PASS. CPU with CUDA hidden, CUDA Graph, Xvfb native control after window close, browser Viser, fresh SITL build and eight Jazzy topics. Both clean 50 s Humble recordings passed integrity checks with the archived binary. First full suites passed (836 + 7 skipped, Jazzy 840 + 3 skipped). Run integrated checks, then verify the exact GitHub branch and workflows. See [release notes](../../docx/validation/blue-standard-release.md).

- 2026-12-16 06:23 UTC | STEP 8 validation complete. Corrected a broken documentation link and refreshed the compact mesh API signature. Verified the 278-entry API, scoped checks and integrated regression run. Standard station and pinned Humble smoke paths are reproducible with external prerequisites. Full qualification remains open for per-step deadlines, DVL forwarding gaps, the older firmware outage, calibration regressions, bitwise repeatability and matched full platform evidence. Preserve the controls, defaults, firmware and filter. Next investigation is the 400 Hz feed and scheduling tails under matched live workloads. Check remote revision and both push workflows for this delivery.

## Starting evidence

Develop a CPU/GPU underwater physics engine for BlueROV2 Standard and local ArduSub SITL. The current user priority is the six-motor BlueROV2; defer other vehicles and the additional UT27 paper-validation campaign unless requested. Existing profiles and use cases remain available.

The six-motor `make blue` station keeps the original `bluerov2_cad` configuration. The optional `bluerov2_cad_fine` increases sealed-envelope resolution. Bundled CAD pools now accept explicit mass, center of mass and inertia. In four paired CPU/CUDA cases, the largest position RMSE was 0.1183 mm, peak separation was 0.1934 mm and contact classifications agreed throughout.

The [station](../../docx/communication.md#viser) now opens MuJoCo Viewer locally and starts the browser on Instruments. Use `make blue-setup` for local operation or `make viser-setup` to also install browser 3D. The original `make viser` command opens Viser directly. With a native viewer on virtual X11, CPU and CUDA Graph each passed eight stick tests. The CPU station also completed ten motion tests and a separate web command after the viewer closed.

The [60 s station comparison](../../docx/validation/bluerov2-cad.md#live-deadlines-on-cpu-and-cuda) at `dbe5c43` used the regular CAD profile with the renderer off. CPU computations over 0.5 ms fell from 13.126% to 7.045% and CUDA Graph from 25.64% to 20.46%. P99 remained 0.886 ms and 0.977 ms respectively. Neither live path met the deadline targets. Both finished disarmed, with neutral PWM and no observed sensor or clock sequence gaps.

At `263330a`, two 120 s runs per device used the finer grid and immediate sensor delivery. Live P99 was 0.673–0.694 ms on CPU and 0.731–0.754 ms on CUDA Graph. The fractions over 0.5 ms were 4.05–4.09% and 24.58–24.86%, respectively. All four runs returned to neutral and disarmed with no observed sequence gaps. Both timing targets remain open. See [measurement tables, graphs and commands](../../docx/validation/bluerov2-cad.md).

The 30 s offline candidate in `tools/blue_horizon_fit.py` reduced pooled yaw RMSE from 0.78102 to 0.71134 rad and relative-depth RMSE from 0.41100 to 0.37322 m on previously analyzed recordings. Yaw-rate RMSE rose 1.29%. The 7 m depth and serpentine yaw regressed. Keep the candidate offline. The four-topic bags lack horizontal position and measured rotor speed. Separate DFKI motion capture now supports relative-position and velocity proxy scores. The tracked-origin offset is unknown.

The [package checks](../../docx/validation/bluerov2-cad.md#unchanged-ros-2-applications-on-local-sitl) exercised unchanged KMU26 Humble binaries and EKF settings with external MAVROS, simulated A50, modeled pressure and local ArduSub on CPU and CUDA. Both firmware builds responded to four axes. With the simulated radio suppressed, 4.8.0-dev returned to neutral after 3.02 s of RC silence. The 4.5.7 SITL build retained its command for the full interruption. Keep the versions separate. Repeated fused IMU stamps, missing custom vision plugin, live deadlines and physical deployment remain open.

The updated 60 s external package checks showed fewer CPU overruns in two comparisons (10.569% to 8.351% and 10.787% to 9.091%). Repeated MAVROS IMU stamps increased on CPU in both comparisons, with large variation between baseline trials. On CUDA, P99 fell from 1.357 to 0.976 ms while the fraction above budget was essentially unchanged (21.933% to 21.956%). Retain the timestamp investigation and the 600 s qualification as open work.

In earlier external application checks, two 120 s repeats per device averaged 2,000 Hz. CPU P99 was 1.188–1.242 ms and CUDA P99 was 1.307–1.507 ms. Each second repeat had one 20 ms gap in the observed 100 Hz clock. Investigate clock delivery and repeated IMU stamps before the 600 s qualification. Keep this workload separate from the station measurements above.

## Development environment

Repository automation lives in `scripts/automation/`. Run `make agent-status` to distinguish installed hooks and a running watcher from files that have only been checked out. The workflow retains the existing physical model and uses the local CPU/CUDA trials. Its short unpaced numbers cannot replace the station measurements. See [automation commands](automation.md) for checks and recovery.

## Priorities and outstanding evidence

1. Reproduce both live workloads and reduce CPU and CUDA jitter while preserving physics and sensor delivery.
2. Verify the two ArduSub SITL builds and each sensor interface. Keep the 4.5.7 interruption failure visible.
3. Resolve clock and fused IMU anomalies, then verify unchanged Humble applications in repeated and sustained runs.
4. Recheck Standard CAD import, physics and the frozen calibration candidate. Independent measurements are still needed.
5. Measure native MuJoCo Viewer and web instruments together, with optional Viser in a separate case.
6. Compare matched CPU and CUDA replays, then independent worlds and reset behavior.
7. Compare Isaac Sim, Gazebo and Stonefish only for matched engineering workloads.
8. Verify clean installation, regression coverage and reproducible delivery for supported configurations.

Keep physical hardware, other vehicles and the additional UT27 paper campaign deferred. Update this checkpoint after each step with the actual result, evidence and next unresolved dependency. Generated state belongs under ignored `.agent-local/`. See the [execution plan](blue-steps-1-8.md) for acceptance criteria.
