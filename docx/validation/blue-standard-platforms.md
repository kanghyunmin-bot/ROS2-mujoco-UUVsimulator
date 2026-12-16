# Standard six | Reduced platform replay

One uninstrumented run and three instrumented runs produced identical files
within each engine (loads, motor trace and all state bytes). The [common model](feedback-replay.md)
integrates a single submerged rigid body for 2,000 steps of 0.5 ms with
state-dependent damping, buoyancy and synthetic thrust. Relative to the
MuJoCo proxy, full-trace COM position RMSE was 1.40 micrometers in Stonefish,
1.28 in Gazebo and 1.24 in Isaac Sim. This measures numerical agreement only.

See the [input digests, errors and three trials](blue-standard-platforms.json).
Timing discards 200 steps, then measures 1,800 completion intervals including
feedback, telemetry and tracing. RTF uses 0.9 simulated seconds. CPU uses
process CPU time divided by elapsed time (100% per core). Peak RSS includes
setup. Entry to first mark excludes launchers, compilation and container
startup, and includes input generation in the native script. Isaac Sim setup
took 130.60, 4.38 and 4.50 s. Its largest sampled process framebuffer usage
was 1,785 MiB. One-second PID samples include initialization and shutdown.
They cannot resolve the score window. Other engines have no GPU samples.

**Full platform comparison is unavailable.** Process boundaries differ
(Python, C++, a Gazebo container and Kit). No equivalent six-motor SITL,
sensor cadence, controls and display integration was available across the
four installations. No platform speed or memory ranking follows. Native
underwater physics against measured data remains outside this replay.

From the repository root, use the isolated environments documented above,
a new directory and a dedicated GPU monitor log. Stop the monitor after all
trials. Leave timing unset for the baseline.

```bash
d=$(mktemp -d)
unset UUV_FEEDBACK_TIMING
nvidia-smi pmon -s um -d 1 -o DT > "$d/pmon.log" &
monitor=$!
for trial in base run1 run2 run3
do
    actions="prepare stonefish gazebo isaac score"
    if [ "$trial" = run2 ]; then actions="prepare isaac gazebo stonefish score"; fi
    for action in $actions
    do
        bash tools/wrench_replay/feedback.sh "$action" "$d/$trial" || break 2
    done
    export UUV_FEEDBACK_TIMING=1
done
kill "$monitor"
unset UUV_FEEDBACK_TIMING
.venv/bin/python -m tools.wrench_replay.feedback_timing "$d/base" "$d"/run{1,2,3} --pmon "$d/pmon.log"
```
