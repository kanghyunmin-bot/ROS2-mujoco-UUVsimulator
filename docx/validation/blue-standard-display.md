# BlueROV2 Standard station checks

This engineering check used one six-motor CAD plant under local ArduSub SITL with the existing managed command path. The physics solver ran on CPU or CUDA Graph. The private 25 Hz render stream never advanced physics. Each 60 s station check exercised eight signed stick inputs and ten motions. The motion sequence completed within the scoring window. Sensor continuity, neutral output after each stick release and disarm were checked separately. The earlier [no-browser dynamic trial](blue-standard-timing.md) used a different command schedule.

The Ubuntu host ran the native viewer on a private 1620 × 1080 Xvfb display and local headless Chrome at 1540 × 960, pixel ratio 1. Mode none used only the browser instruments. Viser used software WebGL through SwiftShader. The browser was a passive observer during the scored motion schedule. No remote desktop encoding, network path or physical display latency was measured.

## Matched observations

The before and after snapshots both logged private frame receipt, the return from native sync and Viser scene update entry on their respective paths. The table reports distinct native updates or server scene updates. Skips count missing 40 ms source stamps between the first and last sample. Age starts at the corresponding physics step start. The station phasing and display handoff are included. None reports receipt at the station. Browser draw bursts group WebGL calls less than 5 ms apart over the open scene. Their rate is a rendering proxy and does not measure monitor refresh. Each configuration has a single trial.

| Version | Mode | Device | Updates/s | Skips | Age P99 ms | Panel Hz | WebGL bursts/s | Compute P99 ms | Over 0.5 ms | Late | CPU % | RSS MiB | Compute VRAM MiB |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Before | mujoco | CPU | 24.43 | 34 | 42.61 | 19.53 | N/A | 0.848 | 8.45% | 19.39% | 371 | 1999 | 0.0 |
| Before | viser | CPU | 25.00 | 0 | 10.40 | 19.39 | 3.88 | 0.651 | 7.60% | 13.12% | 61 | 1576 | 0.0 |
| Before | mujoco | CUDA | 24.43 | 36 | 42.88 | 19.54 | N/A | 0.932 | 20.06% | 45.34% | 404 | 2135 | 392.0 |
| Before | viser | CUDA | 25.00 | 0 | 10.46 | 19.39 | 3.86 | 0.725 | 18.75% | 33.83% | 88 | 1709 | 392.0 |
| After | mujoco | CPU | 25.00 | 0 | 13.57 | 19.56 | N/A | 0.820 | 7.43% | 18.39% | 363 | 1971 | 0.0 |
| After | none | CPU | 25.00 | 0 | 10.40 | 19.55 | N/A | 0.622 | 2.71% | 7.61% | 52 | 1226 | 0.0 |
| After | viser | CPU | 25.00 | 0 | 10.40 | 19.39 | 3.8 | 0.661 | 13.95% | 24.35% | 69 | 1553 | 0.0 |
| After | mujoco | CUDA | 25.00 | 0 | 13.64 | 19.56 | N/A | 0.907 | 20.04% | 42.74% | 397 | 2129 | 392.0 |
| After | none | CUDA | 25.00 | 0 | 10.52 | 19.56 | N/A | 0.699 | 12.55% | 28.77% | 83 | 1382 | 392.0 |
| After | viser | CUDA | 25.00 | 0 | 10.49 | 19.37 | 3.82 | 0.755 | 19.08% | 34.02% | 88 | 1700 | 392.0 |
| Compact | viser | CPU | 25.00 | 0 | 10.41 | 19.39 | 8.6 | 0.669 | 16.77% | 26.77% | 71 | 1553 | 0.0 |
| Compact | viser | CUDA | 25.00 | 0 | 10.48 | 19.38 | 8.54 | 0.730 | 19.32% | 38.46% | 90 | 1674 | 392.0 |

The [machine-readable trials](blue-standard-display.json) include PWM response, panel gaps, memory samples, step statistics and per-stream discontinuities. CPU is median tree utilization with one core at 100%. RSS is summed across the station tree including the native child. Shared pages can be counted twice. Compute VRAM excludes graphics. Chrome and Xvfb are outside the tree. Every motion check passed, but every computation P99 exceeded 0.5 ms.

## Changes and limitations

The sender coalesces equal simulation timestamps and permits one early poll within a 30 Hz long-run budget. The renderer sleeps until a frame arrives or an 80 ms idle timeout expires. Web gauges retain the same scales and units. Chart range calculation avoids allocating intermediate arrays and unchanged values avoid text replacements.

In each native case, suspending just the viewer process left the separate five-second dynamic check operational. After a normal window close the browser started a new manual session, moved the right stick, observed PWM response, stopped, verified all six outputs neutral and confirmed disarm and advancing sensors.

The optional `UUV_VISER_COMPACT=1 make blue ARGS="--viewer viser"` clusters vertices within 2 mm cells on each separate display mesh. It can lose small details. The default keeps the original mesh. Physics, contacts, sonar and CAD displacement always use their original geometry. The [native capture](blue-standard-native.png) includes unused virtual desktop space. See also [web control after close](blue-standard-closed.png) and [compact Viser](blue-standard-compact.png).
