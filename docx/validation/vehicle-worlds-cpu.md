# Serial CPU reference for independent CUDA worlds

`tools.vehicle_worlds_cpu` replays the `vehicle_worlds` seeded commands in
independent native MuJoCo CPU plants. It invokes the same Warp `_commands`
kernel on the CPU and uses the same actuator-index ordering, 100 Hz motor
updates, 0.5 ms physical step, 14.8 V profile, and two motor-idle warmup
steps. The existing CPU T200 actuator and underwater wrench model perform the
loads and native MuJoCo integrates the rigid body. Worlds run serially and are
created independently. Optional seeded uniform per-world currents use the same
random sequence as the GPU command. No SITL, sensors, rendering or external
controller is active.

The tool records final CPU pose, COM velocity, angular velocity, RPM, thrust,
commands and current in `worlds.csv`. With `--gpu-dir`, it checks archived GPU
run settings, world order, seeds, final commands, uniform currents, voltage and
ticks before comparing the available endpoint fields. A difference in final
commands or a mismatched run is an error. RPM and force comparison flags use
the prescribed component limits of 0.05 RPM and 0.002 N plus relative tolerance
of 0.0001. Position and velocity errors are reported as Euclidean endpoint
errors. They are not time-series RMSE. The currently recorded GPU CSV contains
no quaternion or angular velocity. Those comparison fields are explicitly
`null` unless the matching columns are present in the input CSV.

Use fresh output paths and wait until other performance runs have stopped.

```bash
cd /home/khm/UUV-SIM/main
.venv/bin/python -m tools.vehicle_worlds_cpu --worlds 1 --steps 2000 \
  --gpu-dir /home/khm/UUV-SIM/stage4-gpu/worlds/w1 \
  --output /home/khm/UUV-SIM/stage5-comparison/cpu-worlds-w1
.venv/bin/python -m tools.vehicle_worlds_cpu --worlds 8 --steps 2000 \
  --gpu-dir /home/khm/UUV-SIM/stage4-gpu/worlds/w8 \
  --output /home/khm/UUV-SIM/stage5-comparison/cpu-worlds-w8
.venv/bin/python -m tools.vehicle_worlds_cpu --worlds 32 --steps 2000 \
  --gpu-dir /home/khm/UUV-SIM/stage4-gpu/worlds/w32 \
  --output /home/khm/UUV-SIM/stage5-comparison/cpu-worlds-w32
```

The CPU command schedule is precomputed on Warp CPU outside the timed region.
The GPU batch generates commands on device during its timed region. The CPU
physics timer includes direct target assignment, actuator and hull evaluation,
MuJoCo integration, and query-state refresh. Both omit setup and warmup, but
their input scheduling and data movement differ. Therefore the rates are
useful operational measurements with explicitly different I/O scopes, not a
matched end-to-end platform ranking. Neither run includes a controller or
sensor traffic. The final recorded command and seed check cannot independently
prove that every earlier GPU input matched. GPU contact counts are unavailable,
so only no-reset free-water trajectories are in scope. No physical accuracy
claim follows from endpoint agreement.
