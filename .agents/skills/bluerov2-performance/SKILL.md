---
name: bluerov2-performance
description: Profile or benchmark BlueROV2 CPU and GPU simulator performance, numerical agreement and live 0.5 ms deadline behavior.
---

# Bluerov2 Performance

Read `context/project/validation.md` and select an actual comparable baseline before changing performance code. Run benchmarks one at a time with matching scene, profile, duration, warmup, device, inputs and working tree. Use `make agent-benchmark DEVICE=cpu` or `DEVICE=cuda` and `make agent-profile` as appropriate. For a local closed loop use the `tools/qualify_station.sh` procedure in `docx/validation/bluerov2-cad.md`; it runs a committed revision and needs built local ArduSub and free loopback ports. Use `tools/step_report.py` for individual paced-step timing. For dynamic runs, check each raw trace, observation mode, PWM, disarm and sequence gaps with `tools.blue_tick_report`.

Check numerical behavior and sensor delivery after optimization. Report P50, P95, P99, P99.9, maximum, deadline overruns and late finishes in addition to throughput and RTF. The 0.5 ms P99 and under-1% compute-overrun targets apply to the live path, and unpaced physics has a different scope. If a prerequisite or comparison contract fails, retain evidence and do not manufacture a number. Store metadata and raw results in a fresh local output. `make agent-report KIND=benchmark` uses `templates/benchmark.md`. No physical vehicle commands.
