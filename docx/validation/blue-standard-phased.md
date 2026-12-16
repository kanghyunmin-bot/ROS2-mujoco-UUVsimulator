# Phased CPU observations for BlueROV2 Standard

**Keep the existing defaults.** Phasing reduced the share of over-budget steps from 5.56% to 1.09% in two short CPU trials per configuration. Completion deadlines and Ping360 receipt age remain limitations.

Run the six-motor Standard CAD profile with local ArduSub SITL, Newton MuJoCo on CPU and Zenoh. Select the alternate calendar with `UUV_SCHEDULE=phased`. Leave both sensor workers and staged observers off. Unset the schedule to restore the original defaults. The [other calendars](blue-standard-scheduling.md), independent worker options and CUDA graph retain their existing behavior.

## Timing contract

One tick is 0.5 ms. A table of 20 ticks repeats every 10 ms. The simulation thread runs each phase in order. No process affinity, operating system scheduling policy or sensor rate changes.

| Tick | Operation |
| --- | --- |
| 0 | Send flight controller feedback, sample battery load, freeze the acoustic scene and observation, apply device commands and publish the clock, battery when due and settings acknowledgement. If no A50 capture is due, drain existing device and native measurement packets now. |
| 1 | If an A50 capture is due, cast its four beams and compute the Ping360 scan against the captured pose. Otherwise leave this slot free. |
| 2 | On A50 captures, advance the velocity model, dead reckoning and modeled transport at the original observation timestamp. Otherwise use this slot for the Ping360 scan. |
| 3 | On A50 captures, forward available device reports and native sensor messages. Send any completed Ping360 profile last. |
| 4 | No additional observer work. |
| 5, 10, 15 | Keep the usual 400 Hz feedback and sensor delivery path. |

The 100 Hz frame borrows the private acoustic scene until release. Gyro and velocity views are copied at capture. The device models retain their original seeds, timestamps and simulated latency. The Ping360 result and messages held for an A50 capture have a fixed three-tick release offset (1.5 ms of simulation time). Ready measurements on intervening frames keep their original slots. The physical host delay depends on pacing, computation and communication. A later packet never substitutes for an unfinished observation.

Repeated timestamps do not advance the phases. A rewind, odometry reset or clean shutdown drains the remaining work in order before changing epochs or closing transports. A stale scene or an unexpected phase fails the run. The simulator does not retry partially sent frames. A separate worker or CUDA execution would need different scene ownership and release rules and is rejected for this mode.

## Reproduction

Use the [unchanged Humble application fixture](bluerov2-cad.md#unchanged-ros-2-applications-on-local-sitl) with the matching local 4.8 SITL build. Set `ARDUPILOT_ROOT` and `HUMBLE_WORKSPACE` to the validated inputs. Use fresh output paths and run one trial at a time.

```bash
export UUV_PING_WORKER=0 UUV_DVL_WORKER=0
UUV_SCHEDULE=static bash tools/blue_humble/run.sh /tmp/standard-static cpu 60 48
UUV_SCHEDULE=phased bash tools/blue_humble/run.sh /tmp/standard-phased cpu 60 48
python -m pytest -q tests/test_schedule.py tests/test_observation_phases.py tests/test_staged_observations.py
```

## Implementation trials

The local evidence key is `phased-96b2ed3-ZcnurR` from 16 December 2026. The baseline was `96b2ed3`. All five trials used the same Standard model, application fixture, controller build and 60 s analysis window after 14 s of warmup. No CPU pinning, spin reserve, worker or viewer was enabled. A1 and A2 used the baseline static schedule. B1 placed the entire A50 update in tick 1 and scanned Ping360 in tick 2. C1 and C2 split ray queries and the velocity model as above but held all general measurement packets for three ticks. C2 adds the reset fix described below. Rows follow execution order, excluding separately instrumented trials.

Times are milliseconds. Over counts computation exceeding 0.5 ms. Late follows the paced deadline. Original measures against the first release origin without rephasing. Both lateness metrics include the time before the step began.

| Run | Steps | P50 | P95 | P99 | P99.9 | Max | Over % | Late % | Original % |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| A1 | 120000 | 0.151 | 0.518 | 0.628 | 0.869 | 1.565 | 5.470 | 6.504 | 6.508 |
| B1 | 120000 | 0.178 | 0.388 | 0.482 | 0.813 | 1.257 | 0.834 | 2.475 | 2.478 |
| C1 | 120000 | 0.173 | 0.395 | 0.465 | 0.806 | 1.209 | 0.741 | 1.543 | 1.544 |
| A2 | 120000 | 0.148 | 0.520 | 0.659 | 0.930 | 1.524 | 5.651 | 7.187 | 7.189 |
| C2 | 120001 | 0.167 | 0.393 | 0.487 | 0.811 | 1.208 | 0.904 | 2.324 | 2.330 |

A1 and A2 exceeded the computation budget on 11,973 of 12,000 general capture ticks. C1 and C2 exceeded it on 231 of 12,000. Across **all** ticks the combined overrun share went from 13,345 of 240,000 (5.560%) to 1,974 of 240,001 (0.822%). The median cost increased. Original late completion fell from 6.848% to 1.937%. Each C run met compute P99 at most 0.5 ms and fewer than 1% overruns, but neither met the original late target below 1%. Keep this calendar opt-in. Two short observations per policy cannot establish a worst-case bound.

All five runs passed the ten functional checks, averaged 2,000 Hz to the nearest whole hertz and reached RTF 1.000 to three decimals. Each window contained 6,000 clock messages and 600 DVL messages without duplicate or backward DVL stamps. Maximum DVL intervals were 150–160 ms. Equal counts do not imply fixed receipt intervals.

A reset between capture and delivery initially left reserved slots that tried to process the completed batch again. C2 leaves those slots idle. A fixed-input replay compared the original static schedule and the corrected code with both static and phased scheduling. The 86 feedback release times, ordered native payloads, three velocity reports and two position reports matched before network transmission, including a repeated timestamp, rewind, gyro calibration, origin reset and shutdown.

## Restoring earlier sensor deliveries

A separate pair of instrumented runs showed a cost hidden by the functional counts. The C schedule also delayed packets unrelated to a new scan. Compared with A, 130 of 600 native DVL messages, 62 of 600 pressure messages and one of 3,000 IMU messages left three ticks later. A regression test reproduced the delay.

D kept the original delivery slots for these packets by advancing the A50 transport immediately whenever no A50 capture was due. The probe then matched all three streams to their baseline send ticks. D kept Ping360 on tick 1. The same change put some work back on the capture tick. D1 and D2 exceeded the compute target. In the first tick following the capture they incurred 819 overruns across the two trials.

| Run | Steps | P50 | P95 | P99 | P99.9 | Max | Over % | Late % | Original % |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| D1 | 120000 | 0.174 | 0.399 | 0.502 | 0.821 | 1.295 | 1.020 | 2.308 | 2.314 |
| D2 | 120000 | 0.164 | 0.392 | 0.517 | 0.852 | 1.403 | 1.116 | 1.902 | 1.905 |
| E1 | 120000 | 0.177 | 0.400 | 0.564 | 0.841 | 1.734 | 1.423 | 2.655 | 2.659 |
| E2 | 120000 | 0.182 | 0.396 | 0.469 | 0.735 | 1.170 | 0.753 | 1.508 | 1.510 |

**E is the shipped opt-in policy.** E uses tick 2 for a Ping360 scan when the A50 velocity model has no new capture. This uses a quieter slot without changing release time. D and E passed all ten checks in each 60 s run. All four windows recorded 120,000 completed steps, 6,000 clocks and 600 DVL reports without duplicate or backward DVL stamps.

Across two runs, overruns in the first four slots decreased from 12,227 (A) to 1,195 (D) and 900 (E). For the full 20 slots, D and E were close. D had 2,563 computation overruns and 5,063 original misses. E had 2,612 overruns and 5,003 original misses. This is a choice to reduce work in the affected slots while protecting previously ready data. It does not establish an overall speed advantage over D. In E1, 956 overruns occurred in slot 10, outside the modified phases. In E2, 32 occurred there. The cause was not isolated.

For the complete windows, A to E changed computation overruns from 5.560% to 1.088% and original misses from 6.848% to 2.085%. Only E2 passed the computation limits. Neither E trial passed the original deadline limit. The short trials do not justify changing defaults or starting longer qualification runs.

## Receiver timing

A separate 60 s window per configuration used the same read-only input package and an instrumented copy of the local Zenoh adapter. The adapter paired the existing monotonic send attachment with a receive timestamp on the same host. The analysis located each send inside the original step trace and matched stream sequence numbers. The table measures P99 milliseconds from the start of the corresponding feedback tick to adapter receipt. It includes computation, release deferral and transport. It does not measure TCP driver latency or total age since the sensor's modeled capture.

| Native stream | Packets per window | A | C | D | E |
| --- | ---: | ---: | ---: | ---: | ---: |
| Clock | 6000 | 0.835 | 0.749 | 0.587 | 0.666 |
| IMU | 3000 | 0.621 | 0.556 | 0.559 | 0.727 |
| Bar30 | 600 | 0.735 | 1.752 | 0.521 | 0.833 |
| A50 | 600 | 0.775 | 1.779 | 0.729 | 0.889 |
| Ping360 | 5983 | 1.198 | 2.125 | 1.986 | 2.036 |

Compared with A, E preserved the sequence sets, available capture and modeled arrival times, and actual send ticks of every observed IMU, Bar30, A50, battery and clock packet. All 5,983 Ping360 messages moved exactly three ticks and retained their capture timestamps. No missing or duplicate sequences were found in these windows. Receipt time still varied. The E probe had compute P99 of 0.477 ms, 0.829% overruns and 1.768% original misses. Probe measurements are excluded from the primary comparison.

## 400 Hz sensor preparation

On 17 December 2026 we compared the shared sensor code at `274a9b8` with a change to batch the gyroscope and accelerometer axes of a single capture. The two channels retain their own calibration, drift, saturation and quantization. The mount and quaternion operations use fewer temporary arrays. The 400 Hz feedback still runs on the current physics tick. The model keeps the original draw order, 50 Hz host IMU selection, timestamps and delivery queues.

Use the CPU fixture above with the [serial fluid path](blue-standard-cpu-fluid.md), `UUV_SCHEDULE=phased`, both workers off and no spin reserve. For the four traced runs set `UUV_SCHEDULE_TRACE=1`. Run baseline, candidate, candidate, baseline. Pool the raw samples for each version over two 60 s windows after 14 s of warmup per run. Preparation is journal snapshot time minus its nested send interval on ticks with the FCU flag. The full tick includes physics and any waits.

| Metric | Baseline | Candidate |
| --- | ---: | ---: |
| Mean preparation, 48,000 feedback ticks per version | 122.6 µs | 107.3 µs |
| Preparation P99 | 252.3 µs | 167.5 µs |
| Full feedback tick mean | 340.0 µs | 334.1 µs |
| Full feedback tick P99 | 606.1 µs | 672.7 µs |
| Feedback ticks over 500 µs | 1,093 | 1,375 |
| All ticks over 500 µs out of 240,000 | 2,192 | 2,293 |
| All finishes late on the original grid | 5,121 | 4,532 |

Mean preparation decreased in all four feedback slots. Slot 10 had 813 and 31 wall-time overruns in the two candidate runs. The corresponding main-thread CPU counts were 83 and 31. The difference does not identify the source of the wait. This is a local reduction in preparation cost. Overall deadline compliance remains open.

All four traced runs passed the ten functional checks. Of three extra runs per version with the task journal disabled, two per version passed. One baseline and one candidate recording each had one unmatched final MAVROS IMU stamp after the measurement window. The baseline also completed 119,999 ticks in the window. Both failures are retained and excluded from performance comparisons. All ten 14–74 s windows matched every recorded attitude stamp. The two passing untraced candidates ranged from 0.307% to 1.099% of ticks over budget.

With identical inputs, 20,000 randomized cases agreed on mount quantities, every IMU field and generator state. A separate 30 s six-motor replay matched 60,000 recorded plant states, 12,000 FCU inputs, delivery ticks and encoded sensor payloads before network transport. These results cover simulation equivalence on the tested CPU. Local evidence key `sensor-274a9b8-pomPAn`.
