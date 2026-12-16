# BlueROV2 Standard qualification

## Live timing

Use the regular six-motor CAD profile, default physics and immediate sensor delivery. A single Ryzen 9 9950X3D host ran local ArduSub 4.8.0-dev, CPU Newton SolverMuJoCo or CUDA Graph on an RTX 5080. Time windows span 60 s of changing web inputs, or 60 s after a 14 s warmup in the separate Humble job. The short Humble sequence ends with neutral commands. The two workloads have different command owners and different CPU costs.

The managed Newton session now allows up to 60 s for a cold start on either device. The standalone link and direct MuJoCo keep their previous timeout. Reusing compact JSON encoders, clipping and rounding in a private IMU buffer and computing a four-beam median on scalar ranges preserve the sensor schedule. A seeded reference replay produced 5,000 identical IMU samples including a reset, saturation, a configuration change and a final random state check.

An instrumented copy sampled 25,000 ticks per device. Median CUDA stream wait was 241 µs and the median 400 Hz FCU snapshot and send took 174 µs. The CPU snapshot and send took 181 µs. These inclusive values overlap other work. A separate staged-delivery trial increased median capture-to-callback latency for pressure, IMU and DVL by 0.33–0.43 ms. The measurement pairs the monotonic start of each modeled sensor frame with the receiving callback by exact simulation timestamp. Ping360 runs on its own schedule, so only its sequence and send-to-callback delays are reported. No diagnostic wrappers ran in the comparison below.

The 30 s recorded PWM schedule covered 60,000 steps per device. Position RMSE across devices was 2.994 mm before and after, with 155 different contact flags. Comparing versions on each device gave no changed contact flags. This trajectory includes contacts and has no smooth-water gate.

![Live computation before and after](blue-standard-timing.png)

| Workload | Device | Version | Hz | RTF | P99 (ms) | Over budget | Late finish | IMU duplicate stamps |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| App | CPU | before | 2000.000 | 1.00000 | 0.840 | 6.161% | 9.967% | 135 |
| App | CPU | after | 2000.000 | 1.00000 | 0.851 | 6.023% | 9.919% | 147 |
| App | CUDA | before | 2000.000 | 1.00000 | 0.849 | 16.321% | 32.284% | 47 |
| App | CUDA | after | 2000.000 | 1.00000 | 0.811 | 15.741% | 33.653% | 145 |
| Station | CPU | before | 2000.000 | 1.00000 | 0.618 | 1.949% | 4.979% | N/A |
| Station | CPU | after | 2000.000 | 1.00000 | 0.606 | 1.670% | 4.434% | N/A |
| Station | CUDA | before | 2000.000 | 1.00000 | 0.757 | 15.026% | 29.172% | N/A |
| Station | CUDA | after | 2000.000 | 1.00000 | 0.664 | 11.133% | 23.263% | N/A |

The [trial summaries](blue-standard-timing.json) include trace hashes, maximum lag, P50, P95, P99, P99.9 and maximum compute time. Rows pair one trial per version in opposite device order. Variability between sessions limits causal interpretation. The time gate requires at least 2,000 Hz, RTF 0.99–1.01, P99 at most 0.5 ms and strictly fewer than 1% of computations above 0.5 ms. Late finishes include scheduling lag and are scored separately. IMU counts cover full observed sessions.

Station controls, neutral, disarm and stream continuity passed on both devices. All timing gates failed. The CPU application P99 increased from 0.840 to 0.851 ms. Fused IMU duplicates increased on both application runs despite continuous observed clocks. See the sustained trials below for the separate application gate. A fixed-input plant replay does not test middleware scheduling.

## Firmware and simulated sensor failures

To check this specific outage configuration, run `python tools/blue_package.py params.json --standard-outage`. This extends the frame check with six independent motor direction and reversal settings, AHRS orientation and competing radio suppression. A valid export alone cannot establish interruption behavior.

Each trial used a new EEPROM and complete indexed export, the matching firmware defaults, a read-only Humble workspace, Fast DDS on loopback domain 112 and the same [application graph](../communication.md#local-package-checks). In a test copy only, all four modeled A50 beams returned no range with zero incidence from 48 to 50 s. TCP, driver, twist bridge and EKF stayed live. Invalid reports did not propagate as valid twists. A static roll of π converted the DVL frame once. Pressure was absolute Pa at capture time. The response probes covered surge, sway, heave, yaw and reverse after reconnection. All sessions ended disarmed with six neutral outputs.

| Firmware | Device | Parameters | Invalid A50 reports | Lock losses / recovered | RC gap (s) | Neutral (s) | Disarm (s) | Outage |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 6271e15b | CPU | 1404 | 20 | 1 / 1 | 4.84 | 3.08 | 3.68 | PASS |
| 6271e15b | CUDA | 1404 | 20 | 1 / 1 | 4.84 | 3.01 | 3.94 | PASS |
| 30257f01 | CPU | 1373 | 21 | 2 / 2 | 4.84 | None | None | FAIL |
| 30257f01 | CUDA | 1373 | 21 | 2 / 2 | 4.84 | None | None | FAIL |

See the [matrix, rates, time offsets and hashes](blue-standard-matrix.json). The 4.5.7 SITL build excludes the [pilot timeout check](https://github.com/ArduPilot/ardupilot/blob/30257f01185471ab4c1ac544e47d1b4437e44c98/ArduSub/failsafe.cpp#L171-L201). Subsequent manual release cannot qualify an automatic stop. The 4.8 results qualify the tested outage sequence only. Clock alignment, application duration and calculation deadlines are separate gates.

## Unchanged applications over 120 and 600 seconds

The localhost fixture used the STEP 2 ArduSub 4.8.0-dev executable, stock Humble MAVROS 2.17.0, Fast DDS on loopback, domain 112, the same KMU26 binaries and original EKF YAML. Direct commands and competing pilot input were disabled. Joy supplied repeated signed pulses to the existing joystick application. A 4.84 s interruption followed an active command. The clock, DVL, Bar30, Ping360 and MAVLink listeners were passive. The unavailable vision position delta plugin is untested. The registered filter consumes none of its data.

With the original NONE setting the CPU and CUDA matrix runs yielded 102 and 127 repeats in the fused IMU stream. Different data could share the same ROS clock tick. Raw FCU attitude packet times were unique. As a separate launch configuration, load the repository file `ros2/config/mavros_sitl_boot.yaml` last. [MAVROS PASSTHROUGH](https://raw.githubusercontent.com/mavlink/mavros/2.17.0/mavros/src/lib/uas_timesync.cpp) uses FCU time. No IMU samples were rewritten or deduplicated. Match boot timestamps at both ends, preserving separate observer receipt times.

With that overlay and the default plant clock, the two 600 s sessions each contained 60,000 clock ticks in the scoring interval. Eleven steps in each full trace were short by one nanosecond. The [JSON backend](https://github.com/ArduPilot/ardupilot/blob/6271e15bd4a2ef81a0f4ead439cb18188763c271/libraries/SITL/SIM_JSON.cpp#L499-L510) adds floating point microseconds into an integer per FCU frame. A synthetic 400 Hz exchange using the accumulated 2 kHz time lost about 172 ms over 600 s. Rounding the plant time to the nearest tick before capture kept this reproduction below 10 ms. Set `UUV_SITL_TICK_CLOCK=1` for the tested live Newton 2 kHz path. Off-grid origins more than 1 ns from a tick are preserved. Default integration and fixed-input replay retain their clocks.

![Observed EKF rate and median clock offsets](blue-standard-sustained.png)

Score from 14 s with a separate shutdown margin. Each row uses one live run. A and B used the original plant clock. C, D and E used the tick grid. The last column lists failed recording checks over and above the independent computation targets. Inspect filter rates separately. Interruption and final disarm use actual observations. Resource samples about every 5 s include process lifetime CPU averages, RSS, process compute VRAM and board utilization. Summing RSS double counts shared pages.

| Run | Device | Seconds | Clocks | Fused duplicates | EKF Hz | P99 ms | Over 0.5 ms | Late | Integrity failures |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| repeatA | CPU | 120 | 12000 | 0 | 29.50 | 0.819 | 5.832% | 9.287% | None |
| repeatA | CUDA | 120 | 12000 | 0 | 29.43 | 0.681 | 12.027% | 26.965% | None |
| repeatB | CPU | 120 | 12000 | 0 | 29.70 | 0.643 | 5.531% | 7.305% | None |
| repeatB | CUDA | 120 | 12000 | 0 | 29.54 | 0.639 | 13.839% | 26.020% | None |
| soak | CPU | 600 | 60000 | 0 | 19.71 | 0.577 | 3.446% | 6.216% | clock |
| soak | CUDA | 600 | 60000 | 0 | 19.19 | 0.614 | 13.928% | 26.131% | clock |
| repeatC | CPU | 120 | 12000 | 0 | 29.77 | 0.613 | 5.316% | 6.290% | None |
| repeatC | CUDA | 120 | 12000 | 0 | 28.04 | 0.641 | 10.645% | 25.642% | None |
| repeatD | CPU | 120 | 12000 | 0 | 29.63 | 0.726 | 5.617% | 7.492% | fused |
| repeatD | CUDA | 120 | 12000 | 0 | 29.45 | 0.772 | 13.139% | 26.714% | None |
| repeatE | CPU | 120 | 12000 | 0 | 29.70 | 0.612 | 5.457% | 6.510% | None |
| soak2 | CPU | 600 | 60000 | 0 | 29.89 | 0.639 | 5.724% | 7.390% | None |
| soak2 | CUDA | 600 | 60000 | 0 | 29.79 | 0.618 | 12.802% | 25.939% | None |

The CPU D recording ended with one extra fused callback at FCU time 140.754 s. The last observed attitude packet was at 140.734 s. All 5,951 stamps matched in the scored interval [14, 134). Retain the unmatched tail. CPU E repeated the entire trial with all 6,687 stamps paired. The startup and deliberate interruption both generated loss-of-control messages. MAVROS also logged version query retries. The A50 driver stamps samples during processing. Its bridge rejects poor quality, insufficient beams and invalid velocity and requires three good samples to reacquire. Review the recorded maximum gap for each stream separately from TCP driver activity.

In six isolated synthetic EKF tests the full-input and omitted-input responses differed by 1.000 m in depth, 0.401 m/s in forward velocity and 0.500 rad in yaw. Differences after recovery were below 0.001 in each respective unit. These experiments test use of each input. They do not quantify accuracy against a physical vehicle.

See [per-run scores, end states, segmented rates, resource samples and digests](blue-standard-sustained.json). Reprocess local recordings with `.venv/bin/python -m tools.blue_sustained RUN --seconds 600`. Integrity covers observed records, including one owner per input, signed motion, outage, time order, finite filter output and shutdown. A heartbeat is sampled near 1 Hz so coverage allows a period at either boundary. Other topics allow 1 s total at the edges. Check the 30 s bins, internal gaps and computation results before judging support.

Over the corrected 600 s windows both devices paired 29,950 FCU timestamps each with zero repeats. Both showed 2,000 Hz and RTF 1 and failed the computation limits. The simulator's sampled RSS rose by 0.43 MiB on CPU and 0.27 MiB on CUDA. The CUDA process peaked at 392 MiB of reported compute VRAM. Whole-board utilization had a 50% median during that trial. Free storage stayed above 169 GiB. This short sample cannot rule out slow leaks.

The longest corrected CPU and CUDA gaps between forwarded twists were 12.08 s and 9.32 s. The A50 driver still delivered 120 and 92 messages inside the respective gaps. Logs included three-beam and high-FOM rejections against a four-beam minimum and 0.05 FOM maximum. Per-beam validity was not captured for every message. The precise rejection reason for every missing twist remains unverified. Do not assume continuous EKF velocity updates. The original estimator and bridge thresholds remain unchanged.
