# One Ping360 worker for BlueROV2 Standard

**Keep the worker off by default.** In two 60 s runs per mode the share of plant steps above 0.5 ms fell from 5.37% to 1.95%. Both threaded runs missed the computation and completion targets. Results apply only to this machine and workload.

## Use and rollback

For a local CPU experiment, prefix the usual [static schedule](blue-standard-scheduling.md) launch with `UUV_SCHEDULE=static UUV_PING_WORKER=1`. For example, with the local SITL and Humble prerequisites installed and `ARDUPILOT_ROOT` and `HUMBLE_WORKSPACE` set, select a fresh output directory.

```bash
UUV_SCHEDULE=static UUV_PING_WORKER=1 bash tools/blue_humble/run.sh /tmp/uuv-worker-run cpu 60 48
```

The console must report `[zenoh] threaded Ping360 enabled`. Set `UUV_PING_WORKER=0` or unset it and restart to recover ordinary static behavior. Unset both variables to recover the original time gates. The worker requires enabled sonar, a six-motor Standard CAD vehicle, Newton MuJoCo on CPU, Zenoh, unstaged observers and the 2,000/400/100 Hz SITL schedule. CUDA graph overlap, replay, shadow and split scheduling are excluded. The option changes no OS scheduling policy or affinity.

## Ownership and failure handling

The main thread still owns PWM targets, physics, FCU feedback, A50 commands, beams and delivery. The same sensor tick checks the water surface and publishes the clock and any accepted setting acknowledgement before handing off sonar. Two reusable buffers carry the pose, mocap geometry, capture stamp, epoch, settings version, sequence and submerged state. The worker owns a model copy, scene, scan history, random generator and the Ping360 publisher stream. It rebuilds geometry, advances the existing sensor model and encodes updated profiles with the original capture times. A held profile emits no packet.

A third outstanding capture, an unfinished capture at an epoch or settings change, or a worker failure aborts the experiment. There is no wait for capacity and no silent replacement. A worker error surfaces at the next handoff or shutdown. Shutdown drains queued work before closing the session, with a five-second join limit. A timeout indicates a failed run. A new configuration takes effect on the next submitted capture after its acknowledgement. The public packet format is unchanged.

## Matched CPU runs

Local evidence key `worker-ec18ac6-Ttk9B5`, 16 December 2026. A1 used the original `ec18ac6` source, A2 used the candidate with the worker disabled. B used the same candidate with the worker enabled. All four used static releases, local ArduSub 4.8 SITL, TCP A50, Zenoh and the read-only Humble application. A test wrapper restricted simulator threads to CPUs 2 and 3 and SITL to CPUs 4 and 5. Thread placement inside each set remained up to Linux. The 14 s warm-up preceded a 60 s window. Every row passed all ten functional checks and recorded 120,000 steps, 2,000 Hz and RTF 1.000.

| Order | Worker | Compute P99 (ms) | Steps over 0.5 ms | Over (%) | Late from first release (%) |
| --- | --- | ---: | ---: | ---: | ---: |
| A1 | Off | 0.701 | 6,692 | 5.577 | 7.844 |
| B1 | On | 0.664 | 2,741 | 2.284 | 4.924 |
| B2 | On | 0.587 | 1,931 | 1.609 | 3.524 |
| A2 | Off | 0.620 | 6,196 | 5.163 | 6.073 |

Of 12,000 general releases per mode, 11,974 exceeded the budget in A and 2,332 in B. On the immediately following tick the counts increased from 13 to 2,115. This shift alone cannot identify interpreter contention, wake-up latency or CPU competition. Preserve the same-tick A50 consumer until there is evidence of sufficient slack.

Promotion requires P99 at most 0.5 ms and both over-budget and original-deadline miss rates below 1% **on each run**, in addition to functional, rate, receiver and control checks. The 120 s repeats and 600 s qualification were withheld.

## Separate diagnostic runs

One additional A/B pair used host monotonic timestamps, a plant journal and a receiver probe. Instrumentation was excluded from the table above. The plant journal contains all 172,000 ticks. The ordinary step log stores only complete 1,024-tick blocks. All 171,008 shared tick records agree, including the entire analysis window. Probe coverage was limited to the common 14–74 s interval for receiver comparisons.

| Diagnostic (ms) | Static | Threaded |
| --- | ---: | ---: |
| Submit to scan start P99 | 0.002 | 0.458 |
| Scan start through publication or hold P99 | 0.241 | 0.875 |
| Plant tick start to adapter receipt P99 | 1.115 | 1.608 |
| Maximum interval between receipts | 20.244 | 20.904 |
| Plant tick start to successful FCU send P99 | 0.399 | 0.385 |
| PWM callback to first target copy P99 | 0.042 | 0.056 |
| Age of selected PWM at motor target copy P99 | 2.000 | 1.994 |

Each publisher processed 8,600 captures and emitted 8,575 new profiles over the full run. In the measured window, 5,983 new profiles per mode reached the adapter with matching sequence, capture time and release tick. No gaps or duplicates were observed there. The adapter logs stop before the simulator does, so full-run receiver completeness is unknown. Both the receiver P99 and maximum gap increased. The worker completed after the following tick on 4,318 of 6,000 measured captures. The optional plant journal measures the main thread only.

All 24,000 PWM callbacks per window reached a target copy. A local receive index links each callback to use under the servo lock. The 24,000 successful FCU sends have no shared response identifier with asynchronous PWM packets. An exact round-trip latency remains unverified. All 600 A50 capture ticks in each probe exceeded 0.5 ms. The timed interval includes other work. Moving beam calculation requires preserving same-tick delivery and has not been attempted.

For offline reproduction, run `python -m pytest -q tests/test_ping360_worker.py`. The tests compare serialized clock, acknowledgement and profile bytes at fixed poses, including repeated settings, dry/re-entry, pause, rewind and shutdown. They also stall the consumer, mutate the source, exhaust both buffers and inject a send failure. The private diagnostic probes and host artifacts stay outside the repository.

## Compatibility checks

A separate 60 s CPU web control run with the worker enabled showed no sequence gaps, ended disarmed with six neutral outputs and recorded a 0.457 ms compute P99, 0.823% over budget and 1.816% late from the original release. A 60 s Humble CUDA graph run with the worker disabled passed the ten functional checks, with 0.617 ms P99, 11.493% over and 25.200% late. These runs used the usual OS placement and served as functional checks only.

An isolated replay used 500 identical Standard CAD poses at 100 Hz in each pass, the same pipe transport and a fixed Python loop on the producer. The serialized profile streams had identical hashes. After 50 warm-up poses, the time from starting the send through reading the result had P99 values of 1.083, 1.091, 0.744 and 0.748 ms in thread/process/process/thread order. The process showed no consistent P99 advantage in this small test. It does not reproduce the production queue, feedback path or Zenoh traffic.
