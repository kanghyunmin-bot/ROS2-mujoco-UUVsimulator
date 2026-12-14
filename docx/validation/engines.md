# One-vehicle engine comparison

These nine short runs used the same scene assets, fixed six-channel force
commands, current, implicit integrator, fully submerged diagonal damping
and buoyancy, with the native fluid model disabled. Three orders rotate the
engine that runs first. Each run starts from the same free-joint state and
zero velocity. The 0.5 ms timestep gives 400 warmup steps followed by 1,600
measured steps. Pose and COM twist are copied to the host after every step.
The CUDA path includes synchronization and readback. It does not measure the
time spent in copies alone. No pacing, T200 dynamics, sensors, rendering,
SITL or controller transport is active. The one-second horizon is deliberate
to keep the rollout in free water. It does not qualify long-duration operation.

| Engine | Steps/s | Unpaced RTF | P50 (ms) | P95 (ms) | P99 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Native MuJoCo | 21,366 | 10.683 | 0.0465 | 0.0477 | 0.0505 |
| Newton + SolverMuJoCo CPU | 5,206 | 2.603 | 0.1893 | 0.1974 | 0.2228 |
| Newton + MJWarp CUDA | 272 | 0.136 | 3.5869 | 4.1804 | 4.9540 |

Each entry is the median of the three per-run statistics. The table below
uses whole-command resource accounting. It includes imports, compilation,
initialization, warmup and shutdown. Its short native runs are especially
sensitive to startup and sampling. Startup is measured to the ready marker
after warmup. The CPU share uses 100% per logical CPU. Tree RSS can double
count shared pages. VRAM is sampled for identified compute processes and
excludes graphics-only allocations. Zero means no matching allocation
was observed. GPU core occupancy was not measured.

| Engine | Ready (s) | CPU (%) | Peak RSS (MiB) | Peak compute VRAM (MiB) |
| --- | ---: | ---: | ---: | ---: |
| Native MuJoCo | 0.260 | 151.6 | 350.8 | 0 |
| Newton + SolverMuJoCo CPU | 3.119 | 103.8 | 823.2 | 22 |
| Newton + MJWarp CUDA | 4.756 | 101.6 | 932.1 | 356 |

The maximum Euclidean endpoint position difference from the first native
run was 0.0337 mm for Newton CPU and 0.0332 mm for MJWarp, rounded up.
This is a numerical consistency check over a short commanded trajectory.
It does not measure physical accuracy against real observations. Differences
in arithmetic precision, call paths and conversion costs are part of the
measurement. The [nine endpoint states](engine-endpoints.json) and
[per-run table](engine-only.csv) accompany the full output stored under
`/home/khm/UUV-SIM/stage2-ff51c74/comparison/engine1/measured`.

```bash
export OPENBLAS_NUM_THREADS=1
.venv/bin/python tools/compare_engines.py prepare --duration .8 --warmup .2 --repeats 3 --output logs/engine-study
.venv/bin/python tools/compare_platforms.py run logs/engine-study/manifest.json --output logs/engine-study/measured --gpu
```
