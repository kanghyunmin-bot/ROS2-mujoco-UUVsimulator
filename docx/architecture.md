# Architecture and design decisions

See the [UT27 evidence and prior work](validation/ut27-evidence.md) for claim boundaries.

See the [UT27 experimental record](validation/ut27-stage2.md) for the integrated load path, CFD screening, DFKI errors, timing and reproduction steps.

## BlueROV2 model boundaries

| Component | Behavior | Record for comparisons |
| --- | --- | --- |
| Real-time T200 model | Interpolates between measured voltage curves. | Battery voltage (V), PWM (µs), thrust (N) |
| Offline thrust lookup | Selects the closest voltage curve. | Requested and selected voltage |
| Thruster transients | On reversal, the drive passes through zero before accelerating in the opposite direction. | Normalized drive, step size and time constant (s) |
| IMU, Bar30 and A50 | Sensor computation and message delivery run in separate stages. | Timestamp, frame, units, seed and measurement validity |
| C++ depth conversion | Applies scale and offset to z, then clamps finite negative depths to zero. | z-axis direction, scale and offset (m) |

In a positive-up frame, z = −2 m with a scale of −1 and offset of 0 m gives a depth of 2 m. Convert Bar30 absolute pressure (Pa) to a position before using this function.

## Module dependencies

The built site shows a graph of top-level imports in [registered modules](api/python.md). Dark blue marks registered modules and pale green marks their direct internal dependencies. The graph omits external packages and dynamic imports.

<!-- imports -->

## Design decisions

| Decision | Rationale | When to revisit |
| --- | --- | --- |
| Generate documentation with static analysis | Avoid initializing devices or ROS nodes during builds. | When adding runtime bindings |
| Preserve experiment paths | Earlier analysis tools read fixed paths. | Once reproduction tests and replacement paths have been verified |
| Compare public API signatures in Git | Track changes required at call sites even when source files move. | When adding supported languages or external packages |
| Use ROS 2 Jazzy with Zenoh by default | External nodes share the same RMW and domain. | When sensor rates, message sizes, QoS or network topology change |

## ROS 2 transport validation

`make ros2` prints the loaded RMW. The default is `rmw_zenoh_cpp`.
The first launch starts a TCP router at 127.0.0.1 on port 7447. When later processes reuse the router, the original process manages its lifetime. Set `UUV_ZENOH_ROUTER=external` to manage it yourself. SITL JSON and MAVLink use separate paths.

### Local shared memory

Run `source ros2/env.bash` from the repository root in the simulator and subscriber shells. `make ros2` sources it automatically.
The default local configuration requests Zenoh shared memory if `/dev/shm` is writable and has at least 256 MiB free. User-supplied session and router settings take precedence. Small messages or sessions without a shared memory connection may use the regular transport.
To disable shared memory, restart the router, publisher and subscriber with `ZENOH_CONFIG_OVERRIDE=transport/shared_memory/enabled=false`.

### Comparison procedure

Stop the simulator and local router, then use a fresh shell without overrides. The comparison requires Linux, EGL, ROS 2 Jazzy, both RMW packages and unused ROS domains 141–167. Set `ROS_DOMAIN_ID` to change the starting domain.

```bash
bash tools/compare_transport.bash
```

- Start the simulator and subscriber in separate processes on one PC. Rotate the order of default Fast DDS, Zenoh with shared memory disabled and Zenoh with shared memory enabled.
- For each configuration, run six paced trials of 15,000 steps and three unpaced trials of 20,000 steps. Exclude the viewer and SITL. Keep the physics step at 0.5 ms and schedule sensors in simulation time.
- Use ROS 2 sensor data QoS for the 640 × 360 left RGB stream at 15 Hz. Request reliable delivery with queue depth 10 for the IMU. Sensor processing runs at 100 Hz and the default IMU model samples at 50 Hz.
- In the CSV, `publish_ms` measures the publish call. `latency_ms` uses a monotonic clock from immediately before that call to subscriber callback entry. The intervals overlap. Adding them would double-count time. Both exclude rendering and sensor generation.
- Discard the first second of wall time. Match deliveries by topic and original timestamp. Leave latency blank for missing messages. `summary.csv` gives the delivery count and latency percentiles across all received samples in each configuration.
- Real-time factor (RTF) is simulated time divided by elapsed wall time for the entire loop. `sim_cpu_s` measures CPU time for the simulator process alone, excluding the subscriber and router. These local measurements cannot predict remote network performance.

To check the physics loop alone, use `make headless ARGS="--steps 20000 --unpaced"`. SITL requires external pacing and cannot use this option.

## ArduSub and high-level control

`make sitl` starts local ArduSub and MuJoCo in separate processes. They exchange simulated sensor state and firmware servo outputs over JSON UDP. The Python controller connects directly to ArduSub through MAVSDK, using UDP 14540 on loopback by default. Firmware logs and parameters are isolated by run under `logs/sitl/`.

- `make sitl ARGS="--check"` verifies vehicle identity, attitude, servo output and the response to a version request, then exits without arming or changing modes.
- `make sitl ARGS="--ros2"` adds a ROS 2 sensor bridge independent of the MAVSDK control link. `--qgc` opens a separate QGroundControl output on UDP 14550.
- `make ros2 ARGS="--ros2-mavros-compat"` supports controllers using earlier topics and services. See the [migration guide](migration.md) for external MAVROS.

In the default research configuration, sensors and the simulation clock operate independently of ROS 2. See [communication and validation](communication.md) for vehicle state, battery estimates and the ROS 2 adapter.

## Newton and MuJoCo 4.1 migration plan

**CPU rollout, 2026-12-14.** The standard research pool runs Newton SolverMuJoCo by default. The Warp force probe below remains a separate experiment. See [engine selection](migration.md#default-cpu-engine-after-d0935b1) and [qualification](communication.md#cpu-qualification).

### Reproduce the compatibility check

Start at the repository root with Python 3.12 and uv. Each command uses the script's isolated dependencies and loads the original BlueROV2 Standard pool. No SITL, physical vehicle, ROS domain or Zenoh peer is needed.

~~~bash
uv run --no-project tools/check_newton_hydro.py --device cpu
uv run --no-project tools/check_newton_hydro.py --device cuda:0
~~~

The target is [MuJoCo 4.1.0](https://github.com/google-deepmind/mujoco/releases/tag/4.1.0), Newton 1.9.0, MuJoCo Warp 4.1.0, Warp 1.20.1 and NumPy 1.26.4. Use fresh environments for the [MuJoCo 4 package split](https://mujoco.readthedocs.io/en/latest/changelog.html). Keep the original `.venv` usable for rollback.

The probe runs Newton's [SolverMuJoCo](https://newton-physics.github.io/newton/1.9.0/solvers/mujoco.html) with direct site control. A Warp kernel computes fully submerged buoyancy, restoring torque and six-axis diagonal damping from the existing experimental profile. Native fluid density and viscosity are zero on both paths. A separate native MuJoCo simulation evaluates the same equations using NumPy. Compare velocities at the [same world-frame center of mass](https://newton-physics.github.io/newton/1.9.0/concepts/conventions.html). The reference never drives the candidate.

| Check on Ubuntu, baseline source `49b20b9` | Newton with MuJoCo CPU | Newton with MJWarp on RTX 5080 |
| --- | ---: | ---: |
| Maximum linear velocity component difference after one step (m/s) | 3.34e-10 | 9.16e-10 |
| Maximum angular velocity component difference after one step (rad/s) | 1.41e-10 | 2.08e-10 |
| Position difference after one second (m) | 3.36e-5 | 3.32e-5 |

The 13 single steps cover rest, currents of ±0.5 m/s on each translation axis and a unit command on each of six actuators. The separate 2,000-step run combines current and thrust at 0.5 ms per step. These checks compare numerical implementations. They do not validate the CFD coefficients, T200 transients, contacts, sensors, timing or a coupled tether.

The separate 4.1.0 environment also passed 293 existing tests with ROS 2 Jazzy loaded. Each existing engine path ran 2,000 headless steps. The existing Newton CPU adapter passed the 10 s disarmed SITL check with seven native Zenoh streams. These historical checks used the original sensor path. The CPU integration trial below uses independent mount inputs.

### Mounted sensors on the CPU solver

The native runtime uses the same sensor models for `mujoco`, `newton` and the default `newton-mujoco` engine. `BodyMotion` carries a private sample in SI units. The pose and linear velocity refer to the hull origin in ENU. Angular velocity and angular acceleration use body axes. The quaternion order is wxyz. The adapter copies each sample before the next solver update.

- **IMU** computes specific force at the mount. Subtract gravity once and include angular acceleration and centripetal acceleration at the lever arm. The model reports body-aligned FLU vectors. The public stream omits the ideal quaternion.
- **Bar30** uses the pressure port's world height and velocity, including rotation about the hull origin. The pressure model applies its own bias and timing.
- **A50** uses the local velocity at the transducer. The mount and optional trim determine both the FRD velocity axes and the four beam directions. Loss of lock produces invalid packets with null fields.
- **Ping360** samples the acoustic scene at the scan head. A clock rewind restarts acquisition. The A50 and Ping360 still use MuJoCo scene queries. A separate geometry buffer keeps ray queries from moving the vehicle.

`FreeJointInput` reads the completed free-joint pose and velocity and the acceleration from the last physics step. The older semi-implicit solver supplies a velocity difference over that step. The other two paths supply solver acceleration. During fast transients, the last-step acceleration can differ from an instantaneous sample at the end pose by one physics interval. Tests compare a synchronized rotating state against independent MJCF channels before adding modeled sensor errors.

`newton-mujoco` removes the XML sensor definitions before compiling the source scene. The converted solver also has zero channels. It checks hull and actuator layouts, inertia in common axes, mount geometry and collision shapes at startup. One Newton `SolverMuJoCo.step` on CPU advances time. The original scene retains display geometry and acoustic targets. The existing T200 model and the frozen hydrodynamic coefficients supply loads once per update. Native fluid drag stays disabled. The CUDA force probe remains separate.

### Run the CPU solver

Use a fresh environment with Python 3.12. Run `make setup`, then `make blue-setup` for the [native viewer and web instruments](communication.md#viser). Use `make viser-setup` to include the optional web 3D client. Set `ARDUPILOT_ROOT` to your local checkout with a built ArduSub SITL binary. Run `make motion-check` and `make transport-check ARGS="--with-ros2 --seconds 12"`. For a native-only transport check, omit `--with-ros2`. See [the original trial](communication.md#independent-sensor-trial) for a comparison.

### Integration sequence and acceptance criteria

1. **Isolate the upgrade.** Maintain separate 3.12.0 and 4.1.0 environments. Test the existing paths with only the dependencies changed. Keep simulator and control ports private and separate. Require clean dependency checks, both headless launches, the Jazzy test suite, rendering and the disarmed SITL transport check. Retain the current deployment until all later integration checks pass.
2. **Preserve scene and sensor contracts.** The trial import preserved 6 actuator slots, 13 sites and 15 collision geometries. Site names changed, actuator names were empty and 5 MJCF sensor definitions became 0. Verify names, frames, inertia tensors in the same axes, lever arms, collision masks and motor order against the source before using converted IDs. Restore equivalent measurements for `imu_quat`, `imu_gyro`, `imu_acc`, `dvl_vel_body` and `depth_pos`. Test the existing sensor models for bias, noise, latency, timestamps, DVL lock loss and sonar occlusion. Fail on missing inputs. Never fill a public sensor stream with a ground-truth pose or velocity.
3. **Integrate the force path.** Use one Newton state and one clock. Per step, clear external loads, sample the current, add the hydrodynamic wrench once, apply the existing T200 response once and let `SolverMuJoCo` handle contacts and advance the hull once. Port immersion and frame handling before adding coupling. Keep data on the selected device. Test decay in still water, restoring torque, current reversal, wall contact, reset and timestep convergence. Preserve the legacy route for explicit fallback.
4. **Identify coefficients offline in parallel.** Freeze the vehicle geometry, payload, reference frame, mass and inertia. Repeat OpenFOAM drag studies in both directions using at least three systematically refined grids. Check domain and wall treatment, force convergence and held-out speeds. Use forced translation and rotation at multiple frequencies to separate damping and added mass. Check time-step convergence and off-axis moments. The current surge grid difference is 19.27%. Keep the profile experimental until the uncertainty and intended operating envelope are documented. Record mesh and input hashes, units, fit cases, excluded cases and uncertainty with the frozen coefficients. Runtime consumes those coefficients without invoking CFD.
5. **Couple inertia and other bodies.** Test added mass with a consistent effective inertia and corresponding Coriolis term. Require positive-definite total inertia, dissipative damping and stable free decay. Check contact response before enabling added mass. The force-only probe assumes zero added mass. For an independently simulated tether, use Newton's [experimental coupling interface](https://newton-physics.github.io/newton/1.9.0/concepts/coupling.html) with separate ownership of hull and cable. Check equal and opposite attachment loads, energy balance and sensitivity to substeps. A force kernel alone does not constitute a second state solver.
6. **Qualify the integrated system.** Reuse the same input traces, vehicle, seeds and step size across backends. Run all ten motion directions and eight stick releases, verify Zenoh streams and check optional ROS 2 and Viser independently. Separate headless throughput from paced SITL latency. After warm-up, run three 10-minute trials per configuration. Record p50, p95, p99, missed deadlines, sensor gaps, command age and host/device transfers. Proposed targets are RTF 0.99–1.01 for paced operation and p99 compute time below 0.5 ms at 2 kHz. Report misses even if averages pass. Compare batch throughput separately.
7. **Promote or roll back.** Compare fixed profiles on identical replays at 1, 3, 5 and 10 s. Keep the previously analyzed DFKI recordings as regression data. Reserve independent runs for external claims. Report pressure, relative depth and body-rate errors, contact counts and failures. The existing CFD profile increased pooled relative depth RMSE from 0.559 to 0.723 m. If any required check fails, stop only the candidate and keep the previous environment, profile and launch commands. Promote with an explicit dependency and configuration change after review.

## Newton and sensor experiments

Run `make setup` and `make research-setup`, then point `ARDUPILOT_ROOT` at the ArduPilot source tree. `make research` selects BlueROV2 Standard and the experimental `bluerov2_cfd` coefficients. `make research ARGS="--check"` verifies the SITL link, attitude and servo reception and command acceptance, then exits.
The baseline profile remains available as the default because the experimental coefficients increased overall relative depth error in replay.

| Function | Implementation and scope |
| --- | --- |
| Rigid-body integration | Newton 1.9.0 SolverMuJoCo advances the hull once per tick. The semi-implicit CPU adapter is opt-in. |
| Existing physics | T200 dynamics and six-degree-of-freedom fluid forces remain in use. MuJoCo handles contact constraints, thruster forces, acoustic geometry and rendering. Newton performs time integration on this path. |
| Sensor transport | The local Zenoh peer publishes `uuv/bluerov2/{imu,bar30,dvl,ping360}` on TCP 7448. The embedded ROS 2 bridge and native transport are mutually exclusive in one process. A separate adapter can run concurrently. |
| Control | ArduSub uses MAVLink with MAVSDK and JSON UDP with the simulator. The flight controller's internal dynamics input is separate from public sensor packets. |

The native path checks sensor delivery at 100 Hz to align acquisition times for the 50 Hz IMU and 10 Hz pressure and DVL sensors. SITL input runs separately at 400 Hz. Check reception in a second terminal with `.venv/bin/python tools/check_zenoh.py --seconds 20`.

The IMU sends angular velocity and acceleration, Bar30 sends absolute pressure, A50 sends velocity, altitude and a validity flag, and Ping360 sends an angle and an echo intensity array. Sensor generation uses physics state internally. Public packets exclude ground-truth position, velocity and attitude. A50 velocity and altitude are null when bottom lock is lost. Invalid mount inputs raise an error.

In a 20 s sensor-only run before clock and battery streams were added, the receiver collected 1,000 IMU samples, 200 Bar30 samples, 200 valid A50 samples and 1,994 Ping360 profiles spanning 400 directions.

### Assumed sensor mounts

The hull mesh spans −116.3 to +138.9 mm vertically in the body frame. The assumed Ping360 acoustic center is at the top center (+210 mm) and the A50 center is at the bottom center (−150 mm). Ping360 scans horizontally and the A50 uses four beams in the forward-right-down (FRD) frame. The fluid analysis excludes mount geometry and mass.

When an acoustic center rises above the surface, the affected sensor stops scanning or loses its return. The sonar does not backfill packets after resubmersion. The vehicle starts at (−3.25, 0, −2) m to keep the pool walls out of the DVL beams.

Newton includes the six rotating visualization parts in the hull mass and inertia. Buoyancy and gravity use the same vehicle mass of 10.012 kg.
CI checks hull occlusion, four-beam floor intersections, missing bottom returns, invalid velocity, external forces during rotation and contacts.

### Read-only web viewer

`make web` finds only the project's Zenoh-enabled MuJoCo pool window in the same X11 session and streams JPEG frames. Independently, the Ubuntu web server subscribes to `uuv/bluerov2/*` on the local Zenoh peer (`127.0.0.1:7448`). The browser connects to HTTP port 8765 through an SSH tunnel. This viewer cannot send vehicle commands.

![Ubuntu pool and live Zenoh sensor streams](validation/zenoh-view.png)

The rate is the number of packets received by the server in the last 2 s divided by two. After 1 s without data, the viewer shows **No data**.
The loss count sums gaps in each sensor's sequence numbers. A backward jump in sequence or time resets that sensor's count.
Ping360 shows echo intensity by direction over the last 9 s. The FPS indicator measures browser image updates, independently of the physics step rate.

### Runtime performance

The Ubuntu development PC ran three alternating trials per engine using the same CFD profile, default 0.5 ms step and Zenoh sensor publication.
Headless timing excluded SITL, the viewer, the receiver and initial compilation. A separate simulator viewer was open during the trials.

| Engine | RTF over 20,000 steps in three trials | Median |
| --- | --- | --- |
| Newton CPU | 1.9639, 1.9849, 2.0119 | 1.9849 |
| MuJoCo | 3.1540, 3.2271, 3.2525 | 3.2271 |

Run `make headless ARGS="--engine newton --profile bluerov2_cfd --zenoh --steps 20000 --unpaced"` and change only the engine. A separate GUI run with SITL and MAVSDK reached 30 FPS and RTF 1.00. These results do not establish higher single-vehicle throughput for Newton or guarantee hard real-time deadlines. GPU and MJWarp were outside the test scope.

### OpenFOAM drag estimates

We voxelized the 15 exterior meshes in the repository without propellers and closed subcell gaps.
The solver was OpenFOAM v1912 simpleFoam with steady RANS, standard k-epsilon, wall functions, water density 1,000 kg/m³ and kinematic viscosity 0.000001 m²/s.
We applied flow along each positive axis and modeled drag at relative velocity v as `−a v − b |v| v`.

The model assumes symmetry in reverse flow. Rotational damping retains its previous values and added mass remains zero. The model excludes the tether and rotating thruster flow.

| Axis | a (N s/m) | b (N s²/m²) | CFD force at 0.5 m/s (N) | Model − CFD (N) | Grid difference¹ |
| --- | ---: | ---: | ---: | ---: | ---: |
| Surge | 0.02419 | 39.59069 | 9.9111 | −0.00137 | 19.27% |
| Sway | 0.00375 | 69.37317 | 17.3453 | −0.00011 | 2.41% |
| Heave | 0.01943 | 74.69691 | 18.6848 | −0.00090 | 2.75% |

¹ The grid difference is the force difference between 20 mm and 14 mm grids divided by the 14 mm result. The gaps closed by voxelization also vary with the grid. Surge shows particularly strong grid dependence. Interpolation error within a steady simulation alone cannot establish accuracy on a physical vehicle.

On the 14 mm grid (212,142 cells), we fitted the 0.25 and 0.75 m/s points with nonnegative least squares and reserved 0.5 m/s for validation. We compared the 20 mm grid (141,367 cells) at 0.5 m/s. Each force is the mean over the last 50 of 550 iterations. The [per-case forces and numerical residuals](validation/openfoam.json) include changes in mean force, standard deviations, continuity residuals and residuals for each transport equation.

```bash
# Activate OpenFOAM v1912 and use fresh output directories.
.venv/bin/python tools/foam_hull.py logs/fine --historical --pitch 0.014
.venv/bin/python tools/foam_hull.py logs/coarse --historical --pitch 0.020 --speeds 0.5
for case in logs/{fine,coarse}/[012]_*; do
  checkMesh -case "$case" > "$case/check.log" && simpleFoam -case "$case" > "$case/run.log" || exit 1
done
.venv/bin/python tools/fit_foam.py logs/fine logs/coarse logs/fit.json --profiles-out logs/profiles.json
make headless ARGS="--engine newton-mujoco --profile-file logs/profiles.json --profile bluerov2_cfd --steps 2000"
```

### Residuals against onboard measurements

The tables below describe the original SolverSemiImplicit benchmark. Pass `--engine newton` to reproduce that path. The [SolverMuJoCo rerun](validation/onboard-solver-mujoco.json) uses the same four recordings, two profiles and twelve windows per profile. The pooled relative depth RMSE is 0.5583 m for standard and 0.7228 m for CFD. The CFD replay includes 42 steps with contact. These reused recordings support regression testing. Reserve unseen data for independent validation.

The DFKI floor is a MuJoCo plane at −8 m. The importer changes its visual size and grid spacing. The conversion check keeps plane position, orientation, type, body and collision masks, and the regression test compares bottom contact against native integration.

We converted the onboard sensor and servo logs from [DFKI v3](https://zenodo.org/records/17360027) into ROS 2 bags. These are derived files. Each run uses only six RC output channels, voltage, absolute pressure, attitude and angular velocity.

We initialized attitude, angular velocity and pressure from the last measurement at or before the start of each window and assumed zero initial linear velocity. We held measured PWM until the next command and did not reset the vehicle state from measurements after initialization.
Both paths used DFKI surface pressure of 103,520 Pa and pool density of 1,000 kg/m³. The dedicated replay scene uses a 1 ms step.

We excluded the random, circle, 5m, 10m and 15m runs used for earlier calibration. Sensor outputs played no role in fitting the CFD coefficients. The four remaining recordings had also been analyzed previously, which limits their use as an independent external validation set.

We replayed 10 s windows at the start, one third and two thirds of each shared timeline. Measurements were linearly interpolated at sensor capture times. Each residual equals simulation minus measurement. For relative depth, we subtracted the first pressure residual of each window and divided by 9,806.65 Pa/m.

| Recording | Baseline relative depth RMSE (m) | CFD relative depth RMSE (m) |
| --- | ---: | ---: |
| 7m | 0.716 | 0.742 |
| 12m | 0.663 | 0.585 |
| 14m | 0.462 | 0.764 |
| serpentine | 0.287 | 0.783 |
| All 120 s | 0.559 | 0.723 |

The table below gives cumulative relative depth RMSE in meters from the start of each window.

| Coefficients | 1 s | 3 s | 5 s | 10 s |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 0.0438 | 0.1142 | 0.2164 | 0.5586 |
| CFD | 0.0642 | 0.1703 | 0.2985 | 0.7229 |

![Relative depth residuals across 12 evaluation windows](validation/depth.png)

The [paired sensor results](validation/onboard.json) cover 1,200 pressure samples, 6,000 angular velocity samples and contact counts. The second serpentine window included 40 steps with contact under the CFD profile. The scores include this window.
These recordings did not establish the accuracy of physical DVL or sonar measurements. For external validation, designate independent vehicle recordings in advance. Evaluate any model retuned after inspecting these results on new recordings.

```bash
.venv/bin/python uuv_mujoco/real2sim/onboard_bag.py "$DFKI_RAW" logs/bags
for name in 7m 12m 14m serpentine; do
  for profile in bluerov2_standard bluerov2_cfd; do
    .venv/bin/python uuv_mujoco/real2sim/evaluate_bag.py "logs/bags/$name" "logs/$profile/$name" --profile "$profile" || exit 1
  done
done
.venv/bin/python tools/compare_onboard.py logs/bluerov2_standard logs/bluerov2_cfd logs/scores.json
# Use a Python environment with Matplotlib installed.
python3 tools/plot_onboard.py logs/bluerov2_standard logs/bluerov2_cfd logs/depth.png
```

## Independent loads and numerical checks

The runtime reads mounted kinematics and water conditions. The T200, hull
buoyancy and diagonal damping calculations accept SI values without a solver.
The hull adapter supplies water-relative COM velocity and its history, applies
the selected coefficients, and rotates the returned body wrench into world
coordinates. Site thrust enters through actuator control only. The extra shaft
reaction is separate. The solver supplies gravity and integrates once.

The [Warp batch test](validation/warp_hydrodynamics.md) evaluates distributed
loads on the CPU and CUDA. It leaves the online path unchanged. The matrix,
sampled current, wave and distributed implementations remain available from
`sim.physics`. The profile ownership check rejects overlapping drag and
inertia sources. The default added mass stays zero.

For delayed acceleration feedback, `physics.hull.inertia_diagnostics` returns
the effective inertia and spectral radius of the free acceleration error
recurrence. Values at or above one rule out decay of every initial error.
A positive definite effective matrix alone does not guarantee stable explicit
feedback. Tests use synthetic inertias and check work, reversal and step
refinement. Contact with nonzero vehicle-specific added mass still requires
validation before enabling such a model.

### Sealed displacement experiment

Run `make headless ARGS="--profile bluerov2_displacement --steps 2000"`
to select eight non-overlapping sealed proxies from the pool MJCF.
The two foam blocks, two tubes and four end caps contribute volume. Open frame
voids, rotor disks and the unmeasured solid volume of the remaining parts are
excluded. The listed primitives total 0.00799219 m³. We normalize their volume
fractions to the existing neutral volume (0.010012 m³) and apply centroid
changes relative to the configured fully submerged center. This preserves trim
and does not measure the real distribution of displaced water.

The local horizontal plane uses the shared surface sample at the hull origin.
Sphere caps and rotated box cuts use analytic moments. Cylinders use 24-point
Gauss quadrature of circular segments. Dry and fully wet bounds skip clipping.
A low exposed hull may have a destabilizing roll moment when the foam is dry.
No water impact or flooding model is included. The standard profile is unchanged.
