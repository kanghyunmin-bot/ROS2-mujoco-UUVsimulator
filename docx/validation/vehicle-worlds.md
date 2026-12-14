# Independent CUDA vehicle worlds

`tools.vehicle_worlds` runs the integrated Newton SolverMuJoCo/MJWarp plant,
Warp T200 motors and custom underwater loads in independent worlds. One CUDA
world contains one Standard6 vehicle. There is no modeled hydrodynamic
interaction between vehicles. The source scene and `bluerov2_cfd` profile
are initialized through the existing CPU setup, then converted to the actual
CUDA solver. Each world maintains its own plant state, six RPM values, control
commands, uniform world-frame current, simulation tick and reproducible random
seed. With `--current-spread`, per-axis current offsets are independently
sampled within the requested range in m/s. The default current spread is zero.

A device kernel produces independent actuator-index-order commands in the
range [-0.35, 0.35]. Commands and the 0.01 s motor update are refreshed on each
world's 20-step schedule at the 0.5 ms physics timestep. Input changes are
seeded and require no per-step host observation. A reset returns one supported
world to the same warmed state and its initial seed sequence. `--reset-world`
requires a nonzero world and `--reset-step` identifies the step before which
it is reset. This reset path has been checked in free water only. It does not
claim contact-state isolation. Resetting world zero is rejected because the
installed MJWarp reset also clears a shared contact count in that case.

Two initial physics steps, compilation and graph capture happen before the
measured interval. The warmed state remains the starting state and the reported
per-world counters and simulation clocks are reset to zero. CUDA Graph lengths
of 1, 2 and 5 steps are supported. Each captured physical step still performs
its own due-time and command check. A remainder shorter than the selected graph
length runs as individual uncaptured steps. `--no-cuda-graph` keeps the same
commands and physics workload without graph replay.

## Reproduction

Use a new output directory for every run. Do not run CFD, compilation, other
benchmarks or heavy workloads concurrently with a performance measurement.

```bash
cd /home/khm/UUV-SIM/main
.venv/bin/python -m tools.vehicle_worlds --worlds 32 --steps 2000 --output /home/khm/UUV-SIM/stage4-gpu/worlds-32
.venv/bin/python -m tools.vehicle_worlds --worlds 32 --steps 2000 --graph-steps 5 --output /home/khm/UUV-SIM/stage4-gpu/worlds-32-graph5
.venv/bin/python -m tools.vehicle_worlds --worlds 32 --steps 2000 --no-cuda-graph --output /home/khm/UUV-SIM/stage4-gpu/worlds-32-uncaptured
.venv/bin/python -m pytest -q tests/test_vehicle_worlds.py
```

The `make research WORLDS=32` integration can invoke the first command with its
own fresh output directory. `--worlds 1`, `8`, `32`, `64`, `128` and `256` can
be tested separately as memory permits. Run the same input, graph and current
settings when comparing runs. A reset inside the measured interval includes
its cost and any first-use compilation in that interval, so do not mix that
run with no-reset throughput measurements.

## Outputs and interpretation

`result.json` records revision, dirty working-tree status, versions, device,
scenario, seed, graph mode, startup time, synchronized wall time, CUDA event
span, batch rate and aggregate vehicle steps per second. `worlds.csv` records
final per-world seed, tick, position, COM velocity, current, voltage, RPM,
force and actuator commands. `setup.log` contains plant initialization output.
All ticks, motor invalid flags, overflow flags and final states are checked.

The CUDA event spans the complete measured stream interval, including possible
device idle gaps while the host submits work. Wall time includes host dispatch
and waits for GPU completion. `warp_mempool_process_high_bytes` is the process
Warp allocator's lifetime high-water mark and may omit non-pool allocations.
It is not total peak process VRAM. Total VRAM peak, CPU usage, sensor delivery,
SITL response, per-step deadline distribution and full-loop RTF are unavailable
from this tool and are reported as missing or excluded. The unpaced computed
RTF is a throughput ratio, not evidence of sustained real-time control.
