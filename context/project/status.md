# Project status

Last reviewed against `824e33a` on 15 December 2026. Run `make agent-status` and inspect Git before using this summary. The agent state file is local and may be newer than this shared document. Update this page when a task changes priorities, design decisions or validated results, and link evidence rather than copying machine-generated histories.

## Goal and current state

Develop a CPU/GPU underwater physics engine for BlueROV2 Standard and local ArduSub SITL. The current user priority is the six-motor BlueROV2; defer other vehicles and the additional UT27 paper-validation campaign unless requested. Existing profiles and use cases remain available.

The optional `bluerov2_cad` profile has CAD-derived contact proxies and sealed-envelope immersion with a dynamic center of buoyancy. CPU and CUDA use shared clipping equations. Local sensor transport, the Viser station, six T200s and paired CPU/GPU trials were exercised. The matched 60 s checks completed 120,000 steps at 2,000 Hz with zero observed sensor sequence gaps and confirmed disarm. Both live P99 targets remain unmet. Details, limits and graphs are in `docx/validation/bluerov2-cad.md`.

The offline motor initialization candidate uses preceding PWM and voltage. It slightly reduced pooled 10 s yaw RMSE from 0.86217 to 0.85577 rad on previously analyzed recordings. The 30 s depth RMSE and yaw bias increased slightly. The candidate was not deployed. Recorded horizontal position and true rotor speed were unavailable. See `tools/blue_initial_fit.py` and the same validation document.

## Development environment

Repository automation lives in `scripts/automation/`. Run `make agent-status` to distinguish installed hooks and a running watcher from files that have only been checked out. The workflow retains the existing physical model and uses the local CPU/CUDA trials. Its short unpaced numbers cannot replace the station measurements. See [automation commands](automation.md) for checks and recovery.

## Priorities and outstanding evidence

1. Profile and improve the paced 400 Hz control and sensor path while preserving timestamps, sequencing and safety guards. Re-measure CPU and GPU separately under identical conditions.
2. Investigate the 30 s yaw and relative-depth residuals using independent recordings if available. Do not tune on evaluation data or claim unavailable measurements.
3. Validate sealed volume, inertia derivatives, added mass and tether behavior against measured data.
4. Run longer, repeated local qualification after substantive changes. Keep the current 60 s runs distinct from longer trials and the withheld paper campaign.

Portable commands and plots are in the tracked validation document. Generated state belongs under ignored `.agent-local/`; it does not replace tracked technical decisions.
