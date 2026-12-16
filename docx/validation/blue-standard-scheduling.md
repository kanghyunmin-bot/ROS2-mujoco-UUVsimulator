# Cyclic scheduling for BlueROV2 Standard

**Keep the original schedule enabled by default.** In the CPU Humble test, moving sonar work reduced the fraction of steps over 0.5 ms from 5.352% to 1.070%. The limit is below 1%. Neither device qualified for a longer run. The web station already separated this work, and its CPU result did not improve.

## Design and scope

The implementation applies the recurring frame model described by T. P. Baker and A. C. Shaw, [The cyclic executive model and Ada](https://doi.org/10.1007/BF02341919), *Real-Time Systems* 1, 7–25 (1989). This is an engineering use of a known technique. It makes no claim of a novel scheduling algorithm, a worst-case execution bound or hard real-time operation.

Only use this option with the six-motor `bluerov2_cad` profile, Newton MuJoCo, Zenoh, local ArduSub SITL and unstaged observers. The command, plant, hydrodynamics, estimator and independent sensor models keep their existing rates and ownership.

| Setting | Behavior |
| --- | --- |
| `UUV_SCHEDULE=legacy` or unset | Preserve the usual time gates and sonar policy. |
| `UUV_SCHEDULE=shadow` | Use the usual time gates. Raise on disagreement with the precomputed releases. |
| `UUV_SCHEDULE=static` | Apply the table while keeping the original sonar policy. |
| `UUV_SCHEDULE=split` | Also allow next-tick Ping360 work on CPU with the A50 emulator. Experimental, with increased receiver delay. |
| `UUV_SCHEDULE=phased` | [Separate observation and release](blue-standard-phased.md#timing-contract) on the native CPU path. |
| `UUV_SCHEDULE=balanced` | [Distribute acoustic work and align telemetry](blue-standard-phased.md#balanced-cpu-calendar) with the same phased delivery slots. |

The compiler checks a directed acyclic graph of same-tick dependencies before execution. Each task runs on the first tick at or after its release. Missing inputs, cycles and unrepresentable rates fail early. The runtime installs only the following table, anchored at the first completed plant state.

| Work | Frequency | Positions in 20 ticks |
| --- | ---: | --- |
| Physics and fluid loads | 2,000 Hz | All |
| Controller sensor exchange | 400 Hz | 0, 5, 10, 15 |
| General observations and clock | 100 Hz | 0 |

The original pre-step motor update stays at 100 Hz. Feedback applies to later steps. A repeated timestamp releases nothing. A rewind starts a new epoch and a skipped plant tick raises an error. The sensor input path clips and scales a private acceleration vector. Only the acoustic query can cross a tick boundary. Its private scene and capture stamp stay fixed until consumption or shutdown. TCP A50 reports and configuration acknowledgements stay on their original path. CUDA already overlaps this query with integration and still checks the stream and mirrored plant state before capturing current sensors.

This is application-level scheduling inside the simulator. Linux still schedules the process. No affinity, priority, policy or kernel settings change. Residual start delay is time from the later of the paced release and the previous completion to actual entry. It includes loop overhead and wake-up delays. Attributing it solely to the operating system would require additional evidence.

## Matched runs

Base `1d8590c`, local experiment `schedule-1d8590c-0PeQjT`, 16 December 2026. A used the original checkout. B used the v2 snapshot with sonar deferral. Its original mode name was `static`. The final interface calls that policy `split` to keep the latency tradeoff explicit. Run order was A from top to bottom and B in reverse. Each row is one 60 s segment of 120,000 steps at 2,000 Hz and RTF 1.000. CPU uses no graph and CUDA uses graph capture. Both use zero spin. Web means the dynamic station with no viewer. App means the read-only Humble application fixture on SITL 4.8 with the 2 kHz clock. These are individual observations. Differences between single runs do not establish repeatability.

Times are milliseconds. Over counts computation longer than 0.5 ms. Late uses the existing paced deadline. Original retains the first wall-clock origin through the entire run. Both include scheduling delay when counting late completions.

| Run | Load | Device | P50 | P95 | P99 | P99.9 | Max | Over % | Late % | Original % | Functional |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| A | Web | CPU | 0.140 | 0.384 | 0.427 | 0.719 | 1.506 | 0.753 | 1.481 | 1.482 | Pass |
| A | Web | CUDA | 0.332 | 0.545 | 0.571 | 0.838 | 1.106 | 7.462 | 22.250 | 22.250 | Pass |
| A | App | CPU | 0.148 | 0.509 | 0.615 | 0.881 | 1.405 | 5.352 | 6.367 | 6.368 | Pass |
| A | App | CUDA | 0.341 | 0.548 | 0.618 | 0.865 | 1.191 | 11.552 | 25.285 | 25.285 | Pass |
| B | Web | CPU | 0.139 | 0.384 | 0.458 | 0.802 | 1.313 | 0.874 | 1.780 | 1.780 | Pass |
| B | Web | CUDA | 0.329 | 0.542 | 0.569 | 0.827 | 1.117 | 7.109 | 21.584 | 21.585 | Pass |
| B | App | CPU | 0.152 | 0.400 | 0.514 | 0.815 | 1.318 | 1.070 | 2.422 | 2.422 | Pass |
| B | App | CUDA | 0.340 | 0.555 | 0.651 | 0.881 | 1.098 | 14.157 | 26.543 | 26.545 | Fail |

The B CUDA app recording had one unmatched DVL twist at 1.3305 s. The first recorded source message arrived at 1.4305 s. This precedes the 14 s window and still fails the whole-record sensor check. Its cause remains unresolved. All four station runs had continuous sequences and finished disarmed with six neutral outputs.

CPU shadow mode completed 60 s with all 6,000 expected clocks and no release mismatch. A fixed-input test compares sensor payloads, captures and device reports across all four modes, including rewind, pause and close. A separate 30 s PWM replay bypasses sensor scheduling. Against archived same-device trajectories the CPU arrays matched exactly and the largest CUDA state element difference was below 6e-18. The [existing 155 CPU versus CUDA contact disagreements](blue-standard-worlds.md) remain. No cross-device equivalence is inferred.

## Final release policy

C used the final `static` policy with ordinary CPU sonar delivery. D repeated C on CPU after the whole-record check flagged one missing end-of-run callback. Each 60 s run completed 120,000 steps, 2,000 Hz and RTF 1.000. The column definitions match the preceding table.

| Run | Load | Device | P50 | P95 | P99 | P99.9 | Max | Over % | Late % | Original % | Functional |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| C | App | CPU | 0.147 | 0.519 | 0.628 | 0.917 | 1.613 | 5.611 | 6.929 | 6.929 | Fail |
| C | App | CUDA | 0.339 | 0.555 | 0.762 | 0.952 | 1.380 | 14.835 | 27.306 | 27.306 | Pass |
| C | Web | CPU | 0.137 | 0.380 | 0.424 | 0.686 | 1.152 | 0.683 | 1.392 | 1.392 | Pass |
| C | Web | CUDA | 0.333 | 0.563 | 0.641 | 0.884 | 3.551 | 8.998 | 25.277 | 25.278 | Pass |
| D | App | CPU | 0.147 | 0.517 | 0.634 | 0.890 | 1.718 | 5.487 | 6.769 | 6.769 | Pass |

In C on the CPU app path the last source timestamp was 80.744 s, 20 ms after the last fused timestamp. All 2,950 timestamps in the evaluation window matched. The repeat passed the whole-record checks. The earlier failure remains part of the record. The CPU web station passed the compute limits but still missed more than 1% of original deadlines. No pair qualified for promotion or the 120 s and 600 s follow-ups. The separate diagnostics below describe the earlier split experiment.

## Diagnosis and delivery

Keep the diagnostic runs separate from the table above. Each Humble probe recorded 172,000 consecutive steps including warmup and teardown. In a 60 s window it recorded 24,000 controller releases, 6,000 general releases and 600 A50 captures. Job counts can overlap. On CPU the number of general-release ticks exceeding 0.5 ms went from 5,986 to 851 with the split policy. All 600 A50 ticks were still over budget in that run.

In the separate CUDA probe 15,640 of 16,211 over-budget steps contained a controller release. Median host stream wait was 246.7 µs, mirror and kinematic refresh 11.5 µs, and snapshot processing 160.8 µs including 45.5 µs in the send path. These distributions alone do not isolate the cause of a miss.

A local observer instrumented the Zenoh adapter in separate snapshots. It recorded the preceding clock sequence and monotonic receipt time for each Ping360 message. The corresponding 100 Hz source tick was checked against the reported sonar stamp within the 10 ms publication period. This measures plant tick start to adapter receipt on the same host. It excludes any time before that tick and subsequent subscriber processing.

| CPU policy | Echoes | Median (ms) | P99 (ms) | Largest receipt gap (ms) |
| --- | ---: | ---: | ---: | ---: |
| Original | 5,983 | 0.752 | 1.186 | 20.287 |
| Split | 5,983 | 0.922 | 1.551 | 20.191 |

The unchanged capture stamps conceal a 0.365 ms increase in P99 receipt age. Keep CPU sonar on its original path whenever delivery age matters. The observer used for this comparison is an out-of-tree diagnostic. The built-in trace below records plant work only.

## Process affinity

A separate host experiment repeated C and D with [taskset](https://man7.org/linux/man-pages/man1/taskset.1.html) on the two launch commands only. E and F used `taskset -c 2,3` for the simulator and `taskset -c 4,5` for local ArduSub. These four logical CPU IDs represented separate physical cores on one L3 group. The corresponding SMT siblings were outside the masks. Each process could migrate within its pair. Two samples of every live thread's allowed list confirmed the placement in each run. Other processes, including ROS, could still use those CPUs. No policy changes persisted.

All runs used the final static schedule on CPU with Humble, 60 s, 2,000 Hz and RTF 1.000. Compute times are in ms. Residual is the P99 start delay in µs after accounting for the previous step. C and D are the same trials shown above.

| Run | Simulator / SITL | P50 | P95 | P99 | P99.9 | Max | Over % | Original late % | Residual | Functional |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| C | Default | 0.147 | 0.519 | 0.628 | 0.917 | 1.613 | 5.611 | 6.929 | 62.085 | Fail |
| D | Default | 0.147 | 0.517 | 0.634 | 0.890 | 1.718 | 5.487 | 6.769 | 63.804 | Pass |
| E | 2,3 / 4,5 | 0.147 | 0.533 | 0.617 | 0.856 | 1.697 | 5.331 | 6.113 | 55.584 | Pass |
| F | 2,3 / 4,5 | 0.146 | 0.524 | 0.614 | 0.855 | 1.308 | 5.126 | 6.072 | 58.405 | Pass |

Both restricted runs showed lower residual delay and fewer late steps. Two sequential repeats per setting do not control for host load or frequency changes. Neither restricted run met the compute budget. Keep affinity optional and host-specific. Verify the physical topology before using any CPU IDs elsewhere. A single mask around the parent launcher would put both children in the same pool.

## Reproduce and inspect

Use the [local Humble fixture](blue-standard-timing.md) with its original inputs. Supply a fresh result directory on every run. Leave `UUV_SCHEDULE_TRACE` unset when scoring ordinary performance. The fixture already sets `UUV_STEP_TRACE`.

```bash
UUV_SCHEDULE=shadow bash tools/blue_humble/run.sh "$OUT/shadow" cpu 60 48
UUV_SCHEDULE=static bash tools/blue_humble/run.sh "$OUT/cpu" cpu 60 48
UUV_SCHEDULE=static bash tools/blue_humble/run.sh "$OUT/cuda" cuda 60 48
.venv/bin/python -m tools.schedule_screen "$OUT/cpu" "$OUT/cuda"
UUV_SCHEDULE=split UUV_SCHEDULE_TRACE=1 bash tools/blue_humble/run.sh "$OUT/probe" cpu 60 48
.venv/bin/python -m tools.schedule_report "$OUT/probe/steps.bin.jobs" --warmup 14 --seconds 60
```

`UUV_SCHEDULE_TRACE` accepts a new path or `1` to append `.jobs` to the normal trace name. The optional journal records completed, unpaused paced steps in 512-row blocks. It flushes the final partial block on orderly exit. The original time base includes any deliberate pause, so use an uninterrupted run for screening. Thread CPU costs include instrumentation. Stream wait measures host synchronization, mirror includes validation and host kinematics, and snapshot includes the send call. Motor duration is available on CPU only. Never sum nested intervals.

For the same workload, use matching hardware, build, graph options, inputs and observer settings. The screen checks the recorded revision, mode, workload and duration but cannot authenticate uncommitted source changes or the host. It recomputes the existing trial checks. For a repeat it requires both devices to have data and each run of a candidate to pass functionality, at least 2,000 Hz, RTF 0.99–1.01, compute P99 at most 0.5 ms and under 1% overruns. This experiment also requires under 1% late finishes against the original timeline. A repeat nomination does not change the selected device. Review delivery and run longer checks before adopting any replacement. Unset both schedule variables to restore the original behavior.
