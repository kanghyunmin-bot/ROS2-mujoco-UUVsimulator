# Offline physics-rate replay

Twelve unpaced 10 s replays compare native MuJoCo and Newton SolverMuJoCo CPU at actual 500, 1000 and 2000 Hz. There is no FCU and no 400 Hz scheduler.
The same initial random training window and 7m reused-regression window use the standard profile and the same recorded input timeline.
A test-only override runs before MjData, callbacks and solver creation; every integrated time increment is checked against the requested timestep. Deployed timestep policy is unchanged.

Timing excludes the first 0.5 simulated seconds. Compute timing covers run_step; loop timing includes intervening sensor publication, input handling and timing instrumentation.
Throughput and RTF are unpaced capacity measurements, not sustained real-time guarantees. Compute-budget exceedance compares each measured step with its actual physics period; scheduled deadline misses are undefined without wall pacing.
The station benchmark was stopped and timing.json existed before this run began; the gate record is rates1-gate.json.

| Trial | Engine | Hz | Actual dt (ms) | Compute steps/s | Loop RTF | P50/P95/P99 (ms) | Compute over period | Depth RMSE 1/3/5/10 s (m) |
| --- | --- | ---: | ---: | ---: | ---: | --- | ---: | --- |
| random | mujoco | 500 | 2.000 | 10600.3 | 14.621 | 0.0770/0.1799/0.1893 | 0.00% | 0.00458/0.00525/0.04288/0.05683 |
| random | mujoco | 1000 | 1.000 | 11857.3 | 9.279 | 0.0741/0.1796/0.1900 | 0.00% | 0.00424/0.00521/0.04283/0.05669 |
| random | mujoco | 2000 | 0.500 | 12575.2 | 5.384 | 0.0735/0.0927/0.1906 | 0.00% | 0.00424/0.00521/0.04262/0.05664 |
| random | newton-mujoco | 500 | 2.000 | 3183.7 | 5.455 | 0.2936/0.4162/0.4515 | 0.00% | 0.00458/0.00525/0.04288/0.05664 |
| random | newton-mujoco | 1000 | 1.000 | 3327.1 | 3.034 | 0.2876/0.4124/0.4465 | 0.00% | 0.00424/0.00521/0.04262/0.05651 |
| random | newton-mujoco | 2000 | 0.500 | 3408.1 | 1.610 | 0.2840/0.3354/0.4550 | 0.32% | 0.00424/0.00521/0.04262/0.05660 |
| 7m | mujoco | 500 | 2.000 | 10447.4 | 14.361 | 0.0782/0.1823/0.1923 | 0.00% | 0.01708/0.05645/0.08087/0.31429 |
| 7m | mujoco | 1000 | 1.000 | 11654.2 | 9.106 | 0.0754/0.1824/0.1937 | 0.00% | 0.01706/0.05655/0.08082/0.31362 |
| 7m | mujoco | 2000 | 0.500 | 12534.3 | 5.381 | 0.0737/0.0948/0.1919 | 0.00% | 0.01705/0.05634/0.08027/0.31303 |
| 7m | newton-mujoco | 500 | 2.000 | 3189.4 | 5.473 | 0.2925/0.4136/0.4530 | 0.00% | 0.01708/0.05645/0.08059/0.31336 |
| 7m | newton-mujoco | 1000 | 1.000 | 3332.1 | 3.045 | 0.2870/0.4098/0.4360 | 0.01% | 0.01706/0.05648/0.08060/0.31317 |
| 7m | newton-mujoco | 2000 | 0.500 | 3417.6 | 1.615 | 0.2837/0.3317/0.4492 | 0.22% | 0.01705/0.05634/0.08029/0.31273 |

Only two windows and one repetition per setting were measured. Zero initial linear velocity, missing tether effects and the reused regression data limit accuracy interpretation.
All pressure/body-rate residuals, measured timing samples, versions and source hashes remain in the raw run directory.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 .venv/bin/python tools/rate_replay.py /home/khm/UUV-SIM/stage2-ff51c74/calibration/run2/bags OUTPUT
```
