# Project status

Last reviewed against `dbe5c43` and the subsequent deadline checks on 16 December 2026. Run `make agent-status` and inspect Git before using this summary. The agent state file is local and may be newer than this shared document. Update this page when a task changes priorities, design decisions or validated results, and link evidence rather than copying machine-generated histories.

## Goal and current state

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

1. Reduce the remaining 400 Hz control and sensor costs, especially on CUDA. Compare immediate and staged delivery at identical geometry and duration. Preserve timestamps and sequencing.
2. Check the frozen 30 s candidate on independent logs, including signed bias, yaw rate, 7 m depth and serpentine yaw.
3. Measure sealed volume, trim, inertia, added mass and tether behavior before assigning physical values.
4. Extend the repeated local runs after further timing changes. Keep the extra paper campaign deferred.

Portable commands and plots are in the tracked validation document. Generated state belongs under ignored `.agent-local/`; it does not replace tracked technical decisions.
