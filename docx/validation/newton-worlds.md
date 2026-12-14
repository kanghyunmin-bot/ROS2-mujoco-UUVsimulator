# Newton multi-world integration on CUDA

The [Newton replication API](https://newton-physics.github.io/newton/1.9.0/api/_generated/newton.ModelBuilder.html#newton.ModelBuilder.replicate)
places identical scene copies at the same physical origin in separate worlds.
Each receives independent state, one six-channel control and one eight-patch
load calculation. These are independent trajectories, without inter-vehicle
contact or shared wakes. The station still uses a single CPU vehicle.

The probe uses the same scene, 0.5 ms timestep, current, six direct site
commands and fully submerged diagonal damping as the
[one-vehicle engine study](engines.md). Odd-numbered worlds (zero-based)
get the negative command. The body poses come from Newton. The adapter
converts COM velocity to body-origin velocity before evaluating the patches
and applies world forces and moments about the COM once. The solver applies
gravity, site loads and a single rigid integration. Native fluid loads are
disabled. Static parameters, current, flat surface, state and scratch arrays
remain on the device. The hydro kernels compute in float64. The state and
world wrenches passed to Newton are float32.

Buoyant volume is apportioned among eight sealed primitives, shifted to the
existing scene trim and normalized to neutral displacement. The immersed
probe uses the centroid of each primitive and a conservative radius. It
does not reproduce the CPU solid-clipping model at the surface. No sensor,
controller, T200 response, observation export, training policy or reward
calculation runs in the timed region. Newton emits a heightfield-pair
warning when building these scenes. This free-water experiment does not
test heightfield contacts.

### Measurement

A 400-step warmup precedes each measurement. A CUDA graph records two
alternating state-buffer steps. Timing includes 800 graph launches and
device completion, then stops before copying endpoints to the host.
Compilation, setup, graph capture and validation are excluded. Per-world
durations are 0.8 simulated seconds after 0.2 seconds of warmup. These are
medians of three repeats, in forward, reverse and forward size order.

| Worlds | Batch steps/s | Aggregate vehicle steps/s |
| ---: | ---: | ---: |
| 1 | 3,815 | 3,815 |
| 8 | 3,758 | 30,062 |
| 32 | 3,592 | 114,936 |

The recorded positive and negative commands gave distinct surge velocities
of 0.30518 and −0.05811 m/s in the four-world non-graph check. Every graph
endpoint was compared with that uncaptured run using the corresponding
command sign. Maximum component differences across all worlds and repeats
were below 5.6 × 10⁻⁹ m, 3.8 × 10⁻⁹ in quaternion components, 3.0 × 10⁻⁸ m/s
and 1.9 × 10⁻⁸ rad/s. A separate CPU and CUDA test checks the COM velocity
shift, reference point, partial immersion and preservation of other loads
against the NumPy reference. This is a numerical consistency check, with
no measured real-world pose reference.

See [per-trial speeds, sample endpoints and hashes](newton-worlds.json).
All endpoint records are archived in `comparison/batch1` and
`comparison/graph1` under the experiment root. Per-step host readback
in the single-vehicle study and graph execution here represent different
workloads. Throughput is not an end-to-end station deadline result.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
p=.venv/bin/python
"$p" tools/compare_engines.py prepare --duration .8 --warmup .2 --repeats 3 --output logs/batch-source
"$p" tools/check_newton_worlds.py logs/batch-source/common.json logs/uncaptured --sizes 1 4 --repeats 1
"$p" tools/check_newton_worlds.py logs/batch-source/common.json logs/captured --sizes 1 8 32 --repeats 3 --graph
```
