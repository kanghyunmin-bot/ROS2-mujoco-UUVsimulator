# UT27 model and data flow

This guide describes the checked-in single-vehicle implementation at revision
`3e5b9f43f7da9fa34486be68260d2f09bcb8cb0f`. The diagram shows the runtime
boundaries and the data copied on the live CUDA path. Feature existence,
numerical agreement, physical validation and real-time qualification are
separate questions. See the [stage 2 record](ut27-stage2.md) for the older
measurements and their exact revisions and workloads.

![Shared configuration, CPU and CUDA physics paths, and host sensor and controller flow](ut27-data/architecture.svg)

## Execution and ownership

The research-pool CPU default is Newton SolverMuJoCo. Native MuJoCo can also be
selected. Both use the existing CPU T200 and hull load path. On the CPU custom
load path, native MuJoCo fluid density and viscosity are disabled after scene
loading. The solver handles gravity and contacts. Each physics step advances
one rigid-body state once. CUDA selects Newton SolverMuJoCo with MJWarp. The
live CUDA adapter requires the Standard6 model and `--engine newton-mujoco`.
An unsupported solver or device combination is rejected.

The CUDA path evaluates motor and supported hull loads on device, then invokes
MJWarp once per step. Graph capture is optional. Device state, control and
scratch buffers persist between steps. In the single-world live path the
adapter copies a packed pinned-memory mirror and synchronizes the CUDA stream
on every physics step. That mirror includes state, motor values and device
mount stimuli when configured. This is a causal host-sensor interface with a
per-step synchronization cost. It is not a fully device-resident end-to-end
controller loop. IMU and pressure sensor models, DVL and Ping360 ray queries,
noise, modeled delivery, battery reporting, JSON/UDP, Zenoh, MAVSDK and Viser
remain on the host. The existing local ArduSub process receives the JSON plant
feed at its configured 400 Hz cadence. Rendering has its own cadence.

The device plant can construct replicated independent worlds, but the live
sensor mirror explicitly requires one world. The independent-world experiment
has separate workload and validation limits. A shared body of water, vehicle
contact across worlds and hydrodynamic wake interactions are not modeled.

## Shared vehicle and profile parameters

The following values come from the
`uuv_mujoco/scenes/bluerov2_research_pool_scene.xml`,
`uuv_mujoco/scenes/bluerov2/vehicle_body.xml`, and
`uuv_mujoco/config/sim_profiles_bluerov2.json`. All mount
positions are body-origin coordinates. Values are model inputs, not new
measurements.

| Property | Research-pool model value | Unit or interpretation |
| --- | --- | --- |
| Physics timestep | 0.0005 | s, 2,000 physics steps/s |
| Rigid solver | MuJoCo implicit | Native CPU or SolverMuJoCo implementation |
| Hull body mass | 10.01194 | kg, excludes six visual rotor bodies |
| Rotor body masses | 6 × 0.00001 | kg, total body-subtree mass 10.012 kg |
| Hull principal inertia at COM | (0.099, 0.178, 0.269) | kg m² in body axes |
| Hull COM | (0, 0, 0.011) | m |
| CoB site under standard profile | (0, 0, 0.031) | m, 0.020 m above hull COM |
| Fluid density | 1,000 | kg/m³, used for custom hydrostatic force |
| Full-submergence neutral volume | 0.010012 | m³, total subtree mass divided by density |
| Buoyancy scale | 1 | dimensionless, standard and CFD profiles |
| Surface and current | z = 0, (0, 0, 0) | m and world m/s, default profile |
| Fluid half-height | 0.127 | m, ellipsoid waterline approximation |
| Supply voltage | 14.8 | V, fixed profile assumption unless a trace is supplied |
| T200 neutral and deadband | 1,500 ± 25 | µs; supported commands 1,100–1,900 µs |
| Rotor response time constants | 0.04 acceleration, 0.06 braking | s, uncalibrated priors |
| Added-mass diagonal | (0, 0, 0, 0, 0, 0) | kg for translation and kg m² for rotation |

The scene contains six direct site actuators. Their force directions are the
translational parts of the MJCF actuator gear vectors. The four horizontal
axes use ±1/√2 in x and y, and both vertical axes use negative body z. The
recorded propeller spin direction and wiring signs are handled by the actuator
adapter. Shaft reaction torque is separately modeled and its default gain is
zero. Static T200 force, current and RPM data come from the checked-in
performance table in `uuv_mujoco/config/thruster_performance.json`.
Voltage interpolation uses the measured 10–20 V curves. Electrical power is
a model estimate, not a measured battery discharge.

| Mount | Body origin position [m] | Purpose |
| --- | --- | --- |
| `thr_yaw_rf`, `thr_yaw_lf` | (0.1355, −0.1000, 0), (0.1355, 0.1000, 0) | Forward horizontal motors |
| `thr_yaw_rr`, `thr_yaw_lr` | (−0.1475, −0.1000, 0), (−0.1475, 0.1000, 0) | Rear horizontal motors |
| `thr_ver_rf`, `thr_ver_lf` | (0.0025, −0.1105, 0.0675), (0.0025, 0.1105, 0.0675) | Vertical motors |
| `imu_site` | (0.058, −0.021, 0.0905) | Modeled inertial sensor |
| `bar30_site` | (−0.15, 0.04, 0.0925) | Modeled pressure port |
| `dvl_site` | (0, 0, −0.150) | Assumed A50 acoustic center, rotated site |
| `ping360_site` | (0, 0, 0.210) | Assumed scan center |

The acoustic mounts are assumptions. A50 beam geometry and bottom lock are
modeled through scene queries. Ping360 uses acoustic rays and an exposure gate.
These locations and measurements require physical validation.

## Damping coefficients

The CFD profile inherits the standard profile and overrides only the three
translational linear and quadratic damping entries shown below. Angular values
come from the standard prior. Direction-dependent alternatives exist in the
model, but this profile uses the same coefficients for each sign. Values are
not a validated measurement of physical BlueROV2 hydrodynamics. The existing
CFD geometry and grid study have material limitations described in the
[stage 2 CFD record](ut27-stage2.md#cfd-evidence-and-limits).

| Axis | Standard linear | Standard quadratic | CFD linear | CFD quadratic |
| --- | ---: | ---: | ---: | ---: |
| Surge | 1.3125 | 38.1690 | 0.02418956 | 39.59068912 |
| Sway | 9.1435 | 129.6607 | 0.00374976 | 69.37316992 |
| Heave | 2.0150 | 243.2500 | 0.01942964 | 74.69691088 |
| Roll | 0 | 3.992 | 0 | 3.992 |
| Pitch | 0 | 3.992 | 0 | 3.992 |
| Yaw | 0 | 4.860 | 0 | 4.860 |

Translational linear and quadratic units are N s/m and N s²/m². Rotational
linear and quadratic units are N m s/rad and N m s²/rad². The three-axis
translation vector is relative to water. Angular values use body angular
velocity. The profile's added mass is zero.

## Frames and load equations

World vectors use ENU and body vectors use FLU. ArduSub's FRD body and NED
world conventions are applied at the transport boundary. `R` below maps body
vectors to world vectors. `p_o` and `v_o` denote body origin position and
velocity. `r_c` is the body-fixed vector from body origin to COM. Newton's
linear body twist is at the COM. To evaluate origin-based distributed samples,
use `v_o = v_c − ω_w × (R r_c)`. The live diagonal hull load uses the
water-relative COM velocity and the body angular velocity.

For fully submerged diagonal damping, the six-vector is
`ν_r = [Rᵀ(v_c − v_water), Rᵀω_w]`. For component `i`, the damping wrench is
`τ_D,i = −d_i ν_r,i − q_i |ν_r,i| ν_r,i`. Partial immersion scales the
configured terms. The corresponding power `ν_r · τ_D` is nonpositive when
coefficients are nonnegative. The full selected runtime may apply directional,
heave or surface terms where configured. It is therefore necessary to record
the profile and all enabled options for a comparison.

In world coordinates, buoyancy is `F_B = ρ g V_sub e_z`, with the profile
scale included in the effective displaced volume. Its COM moment is
`τ_B = (p_B − p_COM) × F_B`. Gravity is applied by the rigid solver. Site
actuator forces already contribute the moment of their mount lever arm. The
separate reaction torque is added only when configured, avoiding a duplicate
lever moment.

The optional `bluerov2_displacement` profile selects six sealed cylinder
proxies and two foam boxes. Their geometric volume is approximately
0.00799219 m³. Their volume shares are normalized to the 0.010012 m³ neutral
reference, and centroid changes are applied relative to the configured
fully submerged CoB. This preserves a model trim condition and is not a
measurement of the true vehicle's volume distribution. Open-frame voids and
motor solids are not asserted as sealed volume. The CPU and CUDA kernels use a
flat local water plane for this profile. The CUDA hull rejects an active wave
model.

For a sensor offset `r` in body axes, the modeled IMU specific force is
`Rᵀ(a_o − g_w) + α_b × r + ω_b × (ω_b × r)`. The DVL mount velocity is
`Rᵀv_o + ω_b × r_DVL`, and the Bar30 world position and velocity are
`p_o + R r_bar` and `v_o + R(ω_b × r_bar)`. Sensor capture and transport
then add their own schedule, errors and modeled delivery. The solver's
last-step acceleration is used at the mirror timestamp. It can differ from an
instantaneous acceleration evaluated at the new pose.

## CUDA model boundaries

The live CUDA path supports a flat surface, constant per-world current,
single-CoB hydrostatics or the opt-in sealed proxy geometry, six-axis diagonal
damping and supported direction-dependent translation coefficients. The T200
kernel supports its configured response, immersion, optional inflow and
reaction torque under its supported flat-surface and current assumptions.

The live CUDA hull rejects active distributed hydrodynamics, full-matrix
hydrodynamics, wave/free-surface models, spatial current fields, coefficient
scaling, nonzero added-mass diagonal, residual added-mass/Coriolis and several
empirical lift terms. The offline `WarpAddedMassProbe` is a synthetic
comparison tool and is not a coupled live solver. There is no validated live
CUDA added-mass/contact result. A CUDA initialization error is reported rather
than silently selecting the CPU. Check the exact startup log and experiment
manifest for the actual solver, device and enabled options.
