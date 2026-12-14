# Common net wrench replay

This is an integration check. The full BlueROV2 model supplies prescribed
world forces and moments. The reduced rigid proxies cannot sense their own
motion through the water. Their numerical differences do not estimate
hydrodynamic accuracy against a physical vehicle. The probes are also
unsuitable for comparing speed or resources. GUI startup, language bindings,
loop throttling and state reads differ.

Use the six site forces, 0.5 ms timestep and constant current of the
[matched engine reference](engines.md). Include its warmup so the record starts
at rest. At every step, resolve the net force and moment about the base COM,
including gravity, buoyancy, damping and all site levers. The complete 2,000
rows are frozen. Each reduced system gets identical loads at the same times
and integrates its own state from rest, with identity orientation and zero
initial COM displacement. Zero native gravity and no other external forces
are required. No other fluid model, ceiling, bottom, tether, motors, sensors
or controller participates in the reduced systems.

The common proxy mass is 10.012 kg. The principal inertia is the base-link
diagonal (0.099, 0.178, 0.269) kg m². The six 10 mg rotor bodies from the
source scene contribute to total mass. Their separate joints and small
inertia contributions are omitted equally in all four proxies. The collision
shapes are inactive in this test. The source vehicle trajectory is kept
separately. Integration differences are computed against the native MuJoCo
proxy with all six components of the same saved net load.

- Stonefish 1.5 / Bullet 3.17 receives the load in an actuator callback
  after the engine clears its forces. Gravity is set during BuildScenario,
  after manager initialization. Bullet uses the default implicit-body
  gyroscopic scheme. Read the live rigid transform, bypassing interpolation.
- Gazebo Sim 8.15 runs the physics system headlessly in a local Jazzy image.
  A [one-step wrench](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Link.html)
  is applied in PreUpdate at a link origin coincident with the COM.
  PostUpdate records the public link state. The results include all samples.
  The first few velocity observations include larger deviations than the
  rest of the trace. No outliers were removed.
- Isaac Sim 6 uses the CPU PhysX backend and a single USD rigid body with
  explicit mass, inertia and COM. The
  [simulation manager](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/py/source/extensions/isaacsim.core.simulation_manager/docs/index.html)
  advances physics, and the tensor view supplies state. This tests PhysX
  integration only. The OceanSim perception extension is outside this test.

### Differences from the native proxy

All three repetitions of each implementation produced identical per-engine
state-file hashes on this machine. The following are RMS differences over
all 2,000 post-step observations, with no fitting or time shift. Position
and both velocity measures are RMS Euclidean distances, attitude is the
shortest rotation angle and vertical is the absolute world-z component
before RMS aggregation. The last column is not a measured depth error.

| Engine | COM (m) | Attitude (rad) | COM velocity (m/s) | Angular velocity (rad/s) | Vertical (m) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Stonefish | 4.80e-19 | 2.04e-7 | 4.40e-18 | 3.69e-7 | 1.09e-19 |
| Gazebo | 2.53e-8 | 2.11e-7 | 1.32e-5 | 2.69e-5 | 6.96e-11 |
| Isaac Sim | 1.63e-8 | 2.30e-5 | 1.38e-7 | 5.44e-5 | 1.30e-10 |

Small values near machine precision are consistent with the same discretized
force and translational update. Each integration uses the engine's own
rotational discretization and arithmetic. No performance ordering follows.
The [reference hashes and three repetitions](wrench-replay.json) correspond
to `comparison/wrench1/trial{1,2,3}`. The initial Stonefish test retained
gravity and was excluded after the first-step check. The Isaac startup
attempts without a valid stage or with a shader timeout were also excluded.
The archived diagnostics include the failed attempts.

### Reproduce

The script uses the existing Stonefish installation and conda toolchain,
the local Gazebo image and the standalone Isaac Sim interpreter. Adjust
`STONEFISH_PREFIX`, `SF_TOOLCHAIN` and `ISAAC_PYTHON` if needed. The Docker
image is local and execution uses an isolated network. The source files
use each engine's own public executable interfaces. Execute from the
repository root with a fresh destination.

```bash
set -eu
.venv/bin/python tools/compare_engines.py prepare --duration .8 --warmup .2 --repeats 3 --output logs/new-source
for action in prepare stonefish gazebo isaac score; do
  bash tools/wrench_replay/replay.sh "$action" logs/new-proxies logs/new-source/common.json
done
```

The first line of `loads.txt` holds the sample count, step size, mass and
three principal moments. Remaining rows are world F xyz and τ xyz in SI.
The pose and velocity files contain post-step time, COM displacement,
quaternion xyzw, COM velocity and angular velocity in world axes.
The checks reject nonfinite or missing rows, time mismatches and nonunit
quaternions. The scorer checks the reference and input hashes and does
not adjust time alignment.
