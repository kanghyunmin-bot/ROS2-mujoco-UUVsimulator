# Unattended plain-CUDA station observation

The plain CUDA managed-link attempt failed recent-attitude validation after
repeated heartbeat timeouts. At approximately 235 physics steps/s with a
0.5 ms simulation step, RTF is approximately 0.118. Simulation-time sensor
cadence therefore supplies fewer wall-time packets. Existing manual-input,
heartbeat, arming and freshness guards remain active.

`tools/observe_station.sh` archives commit `3e5b9f4` into a new directory,
launches its real local Viser and ArduSub SITL station with CUDA Graph disabled,
and runs a separate passive recorder copied from the current checkout. It
never sends WebSocket control messages, arm requests, manual inputs or motion
requests. The existing managed station still owns its normal telemetry
configuration and local firmware lifetime. Every repeat uses a fresh archive.

Run the following only after other timing work has finished.

```bash
cd /home/khm/UUV-SIM/main
export ARDUPILOT_ROOT=/home/khm/robotics/underwater/ROS2-mujoco-UUVsimulator/ardupilot
for repeat in 1 2 3; do
    bash tools/observe_station.sh "/home/khm/UUV-SIM/stage4-gpu/plain-observation-$repeat" 600 || break
done
```

The observer requires the exact CUDA `graph=0` log marker and station health,
then records until the raw trace covers 600 wall seconds after a fixed
5-second warmup from the first physics tick. The trace persists blocks of
1,024 steps, so collection continues until the last complete block covers the
window. Process exit, absent startup readiness or a stalled trace produce a
failure artifact and a nonzero exit. A persisted trace that stops advancing
for 30 wall seconds also fails the observation. Unexpected armed telemetry
stops the local owner and preserves the failure. WebSocket or Zenoh loss is recorded and
does not become a false claim of control availability. The observer reconnects
passively and preserves `null` armed states. Panel availability carries each
observation forward for at most 0.5 seconds.

`observation.json` keeps observation completion separate from unavailable
closed-loop motion. It contains wall delivery rates, sequence discontinuities,
maximum gaps, panel availability and the original per-step timing results.
It also reports lag against the original uninterrupted 2,000 Hz timeline and
scheduler-discarded lag, since the existing catch-up scheduler can reset its
scheduled deadlines. No integrated steps are inferred from discarded deadlines.
`observations.jsonl`, `observer-events.jsonl`, `steps.bin`, `resources.jsonl`
and `station.log` retain raw evidence. Harness hashes and the archived
revision identify the measured implementation and recorder separately.

These results support a disarmed service-availability and cost observation.
They do not satisfy the full closed-loop motion protocol or establish
comparable actuation load with the successful CPU and CUDA Graph trials.
The Viser server is active while browser rendering is absent. Raw packet
recording adds observer CPU and disk work outside the sampled station tree.
No tests or live execution were run while another measurement was active.

If the Viser owner itself exits, the wrapper preserves its failed attempt.
A subsequent diagnostic may use the same revision's managed `simulation()`
context as the process owner, keep the local firmware and sensor pipeline,
and omit the Viser pilot. Such a protocol must be recorded separately because
it removes the requested Viser server and still cannot claim valid manual
closed-loop operation. Do not relax freshness guards to obtain motion passes.
