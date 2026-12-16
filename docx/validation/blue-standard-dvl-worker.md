# A50 DVL worker for BlueROV2 Standard

**Keep the worker disabled for normal use.** A dedicated thread can now compute the four A50 beams and the modeled bottom-track velocity. In a pair of 60 s Humble runs, the main thread still waited for 1,713 of 1,720 queries. The fraction of steps over budget decreased slightly while the fraction of late completions increased. No configuration met the full timing criteria.

## Running the experiment

The opt-in requires the [static CPU schedule](blue-standard-scheduling.md), six-motor Standard CAD, Newton MuJoCo, unstaged Zenoh observers and local SITL at 2,000/400/100 Hz. It works independently of the [Ping360 worker](blue-standard-threading.md). CUDA, replay and other schedule modes reject this setting. The existing TCP device service keeps its own thread.

With the Humble test prerequisites, matching ArduSub 4.8 checkout, `ARDUPILOT_ROOT` and `HUMBLE_WORKSPACE` set, use a fresh destination for each run.

```bash
UUV_SCHEDULE=static UUV_DVL_WORKER=1 UUV_PING_WORKER=1 \
    bash tools/blue_humble/run.sh /tmp/uuv-a50-combined cpu 60 48
```

Look for `[dvl] threaded A50 beams and velocity enabled`. Set `UUV_DVL_WORKER=0` or remove that variable and restart to restore serial DVL computation. Unset all three variables to restore the original scheduler and sensor policies. The simulator sets no affinity or operating system priorities.

## What runs in parallel

1. The plant captures filtered DVL site velocity and the current acoustic scene. It resolves surface height, tilt and mount trim before submitting a query. At most one job is outstanding. The worker reads the private acoustic scene until the producer collects the result. It never reads the live plant data.
2. The worker casts all four rays in one MuJoCo call and runs the same seeded A50 velocity model used by the serial path. During this interval the producer handles pressure, IMU, FCU transmission, battery and device commands. The worker has exclusive access to the velocity model's random stream while sampling.
3. The producer consumes the result on the same simulation tick, before advancing the device clocks and dead reckoning. The regular sample must match the scheduled device timestamp. The initial capture and captures requiring a reset or retiming use the serial sampling path after the original clock logic, with the worker's ray results. No stale velocity substitutes for a missing sample.
4. The main thread processes telemetry and position deliveries even when no new beams are due. Gyro calibration and origin resets keep their original application order. Shutdown joins the worker before releasing the peer. A second outstanding query, a stale result, a worker error or a one-second response timeout fails the run. The timeout is a liveness check. The 0.5 ms timing budget still applies.

## Matched CPU measurements

Evidence key `dvl-6317c8c-m38hdC`, 16 December 2026. The table follows execution order. A1 used the original `6317c8c`. B used a beam-only prototype. C used the beam and velocity worker. A2 and A3 disabled DVL threading on the respective candidate builds. A2 closes the first comparison and opens the second. The two comparisons share that run.

All seven runs used local ArduSub 4.8 SITL, the TCP A50 emulator, a read-only ROS 2 Humble workspace, Zenoh and threaded Ping360. An external wrapper selected CPUs 2 and 3 for the simulator and 4 and 5 for SITL. Each 60 s window followed a 14 s warm-up, included 120,000 steps at 2,000 Hz and RTF 1.000, and passed the ten functional checks. The observer recorded 600 DVL messages per window without duplicate or backward stamps. This does not guarantee constant host-side delivery intervals.

Times are milliseconds. Over counts computations longer than 0.5 ms. Late uses the paced deadline. Original uses the first release origin throughout the run.

| Run | DVL | P50 | P95 | P99 | P99.9 | Max | Over % | Late % | Original % |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| A1 | Serial | 0.148 | 0.417 | 0.546 | 0.728 | 1.257 | 1.353 | 3.169 | 3.163 |
| B1 | Beams | 0.151 | 0.417 | 0.554 | 0.788 | 1.274 | 1.420 | 3.456 | 3.453 |
| B2 | Beams | 0.152 | 0.417 | 0.595 | 0.777 | 3.533 | 1.978 | 3.746 | 3.742 |
| A2 | Serial | 0.151 | 0.413 | 0.576 | 0.735 | 1.612 | 1.567 | 3.047 | 3.042 |
| C1 | Beams and velocity | 0.148 | 0.414 | 0.563 | 0.880 | 1.611 | 1.415 | 3.489 | 3.486 |
| C2 | Beams and velocity | 0.149 | 0.415 | 0.559 | 0.871 | 1.110 | 1.393 | 3.481 | 3.473 |
| A3 | Serial | 0.150 | 0.415 | 0.564 | 0.713 | 3.297 | 1.526 | 3.207 | 3.204 |

In B, beam-only processing increased the combined overrun share from 1.460% to 1.699%. In C, adding the velocity model and collecting later in the tick changed the share from 1.547% (A2/A3) to 1.404% (C1/C2). The original late share rose from 3.123% to 3.480%. These small samples show no consistent real-time advantage.

Worker counters include the complete 86 s recordings, separate from the table's 60 s analysis windows. Each C run completed 860 queries and computed 859 velocity samples on the worker. The initial sample used the original time anchor. C1 waited on 857 queries and C2 waited on 856. Mean wait when the result was unavailable was 218 microseconds across the two runs. This includes scheduling and handoff costs. The observations cannot isolate interpreter or OS scheduling overhead.

## Impact on capture ticks

A separate diagnostic pair enabled the main-thread schedule journal. All 171,008 complete-block step records matched the corresponding entries in each 172,000-tick journal. The sensor mask identified every 200th tick as an A50 capture. The 60 s windows contained 600 such ticks each. All 600 exceeded 0.5 ms in both runs.

| DVL setting | A50 tick median (ms) | A50 tick P99 (ms) | Other 100 Hz observation tick P99 (ms) |
| --- | ---: | ---: | ---: |
| Serial | 0.669 | 0.860 | 0.585 |
| Beams and velocity | 0.850 | 1.079 | 0.630 |

The capture ticks also include feedback, motor and other sensor work. These are complete tick durations. With the worker enabled the main-thread snapshot timing includes the acoustic scene preparation and dispatch. Do not add the overlapping geometry duration to it. Waiting is included in the step cost. The observed capture ticks got slower. Keep the worker experimental. The 120 s and 600 s qualification runs require P99 at most 0.5 ms and both computation overruns and original-deadline misses below 1% in each short run.

## Regression checks

Run `python -m pytest -q tests/test_dvl_worker.py tests/test_staged_observations.py` in the simulator environment. The tests cover read-only scene use during plant motion, dry beams, one outstanding job, wrong timestamps, failure propagation, shutdown, device clock offset and drift, repeated ticks, rewind, reset and gyro calibration. They compare velocity and position reports and native measurement payloads on identical inputs, both with and without the TCP device fixture.

The same fixed-input Standard CAD fixture ran against the original revision and the final candidate with the worker off and on. Recorded release times, native packet contents, three velocity reports and two position reports matched exactly, including a reset and gyro command. This check compares simulator outputs before network transmission.

An independent 60 s CPU web station run enabled the DVL worker alone. The station recorded 697 DVL packets across the observation period, no sensor sequence gaps or decode errors, neutral outputs on all six motors and a disarmed final state. The measurement window reached 2,000 Hz and RTF 1.000, with 0.440 ms compute P99, 0.725% over budget and 1.578% late from the original release. This is a functional check under a different workload.

## Runtime ownership correction

The matched measurements above preceded a lifecycle correction. The initial integration looked up the worker on the native publisher. A publisher test double could therefore appear to have an active worker even on the non-SITL path. The sensor runtime now creates, owns and stops its DVL worker independently of the publisher. The existing non-SITL test and the fixed-input comparison passed again without changing that regression test.

A separate repeat with both workers enabled after the correction passed all ten checks, observed 600 DVL messages without duplicate or backward stamps and reached 2,000 Hz and RTF 1.000. Its compute P99 was 0.591 ms with 1.886% over budget and 4.148% late from the original release. The producer waited on 854 of 860 queries over the full recording. This repeat is excluded from the earlier paired figures.
