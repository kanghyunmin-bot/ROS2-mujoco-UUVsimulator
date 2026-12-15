# Migration guide

## Separate local viewer and web station

`viser_app.Console(pilot, port)` now starts MuJoCo Viewer when the live station runs.
Use the keyword-only argument `viewer_mode="none"` to skip the desktop window or
`viewer_mode="viser"` to start the browser on Viser 3D. The default `viewer_mode="mujoco"`
opens the web dashboard on Instruments, even when the browser previously saved a 3D preference.
The offline calibration station never launches a renderer.

Use `make blue-setup` for local operation. Existing installations with `make viser-setup`
already include the web dependencies. The `make viser` shortcut keeps the original CFD profile
and starts in browser 3D. See [station modes](communication.md#viser) for CAD and remote options.

## Offline vehicle calibration

Existing calls to `viser_app.Console(pilot, port)` keep the live station behavior.
The new keyword-only `offline=False` accepts `True` to serve calibration without a pilot.
Use `make viser ARGS="--calibration-only"` for this mode. The [vehicle calibration guide](vehicle-lab.md)
describes the optional import file and the existing version 1 package route.

## Optional CUDA execution

The two trailing fields on `pilot.Options` are `device="cpu"` and
`cuda_graph=None`. Existing CPU invocations need no changes. Select
`--device cuda` with `--engine newton-mujoco` to use MJWarp on the first
visible CUDA GPU. Graph replay is on by default for this device. Use
`--no-cuda-graph` for plain execution. The device is selected at startup.
Restart the simulation to change it. Unsupported combinations fail explicitly.

## Mounted sensor inputs

After `75d2227`, the native runtime requires a free `base_link` with rigidly attached `imu_site`, `bar30_site` and `dvl_site`. Enable the IMU, Bar30 and A50 models. When using Ping360, provide its configured mount. Preserve these sites when editing a scene. The old XML measurement channels remain available for comparison and direct ROS compatibility. The native path ignores `ROS2_UUV_IMU_ACCEL_SOURCE` and uses motion at the IMU mount.

## Default CPU engine after d0935b1

Create a fresh Python 3.12 environment with `make setup` and `make viser-setup`. Keep the old environment and source together for rollback. The engine used for a run is logged at startup.

| Entry point | Engine when omitted |
| --- | --- |
| Standard research pool with custom loads, including managed SITL, Viser, research, motion and transport checks | `newton-mujoco` (Newton 1.9.0 SolverMuJoCo CPU, MuJoCo 4.1.0) |
| Direct ROS 2, custom scenes or vehicles, general replay and native fluid | `mujoco` (native MuJoCo) |
| Paired DFKI `evaluate_bag.py` | `newton-mujoco` on the validated plane scene, at 1 ms |

Use `--engine mujoco` for native integration, or `--engine newton` for the original semi-implicit adapter. Its implementation moved to `physics.legacy.semi_implicit`. The old import remains valid. `pilot.Options.engine` now defaults to `newton-mujoco`. The hydrodynamic model named `legacy` denotes external forces and is independent of engine selection. Native fluid density and viscosity remain zero on the Newton CPU path. Explicit requests for incompatible engine options fail rather than switching engines. Use the Zenoh adapter to publish ROS topics from SolverMuJoCo.

For a full rollback, check out `d0935b1` in a separate worktree and install that revision's requirements. Keep the original virtual environment at its original path when restoring it because entry points can contain absolute paths. Zenoh keys and units are unchanged.

## English interface and documentation

Refresh the browser tab after updating from `ae0d98b`. The station and read-only viewer now display English labels. Select **Manual** and **Start control** to arm the local simulator. Select **Stop & disarm** or press Esc to disarm. The station URL, SSH forwarding, command identifiers, sensor keys and units are unchanged.

## Joysticks and sensor instruments

After `7ab5332`, `make viser` serves an integrated control station at its default address. Run `make viser-setup` once after upgrading and refresh any existing browser tabs. The optional Viser client connects at `/scene`. Keep the existing SSH forward. `viser_app.panel` now returns telemetry values in place of HTML. Use `Pilot.steer` for manual input. See [the control station](communication.md#viser) for controls and disconnect behavior.

## Viser and live thruster mapping

The reference commit is `549575a`. On the default BlueROV2 SITL path, VECTORED already handles the sign of the two front channels. The simulator now applies that sign once. Repeat earlier runs if horizontal thrust canceled out or sway and yaw appeared to be swapped.
Offline replay retains both standard wiring and the explicit `dfki` mapping. Check the mixer before applying this correction to other vehicles.

The MAVSDK process forwards verified FCU heartbeats to the physics process through a local socket. The physics process cuts thruster input when the last valid heartbeat is more than 2.5 s old.
The four original manual axes remain available with an optional `roll` input. Viser and motion tests start a dedicated local SITL instance. Use `make web` for the original read-only viewer.

## Native communication and power consumption

The previous baseline is `62f1d24`. The original four sensor keys and fields and the commands `make ros2` and `make research` remain compatible.
Subscribers to `uuv/bluerov2/*` must distinguish the new `clock`, `battery` and `vehicle` streams.
The battery model replaces the fixed `ROS2_UUV_MAVROS_BATTERY_*` values. Check the sign of ROS discharge current and the handling of missing charge estimates.

Use `make research` for a simulator independent of ROS 2. Run `make ros2-adapter` in another terminal to receive the same session on ROS 2 topics.
[Communication and validation](communication.md) lists the new keys, units and scope of `make transport-check`. The embedded ROS 2 compatibility path has no scheduled retirement date.

## MAVROS compatibility

At `7b15885`, `make ros2` provided MAVROS-style topics and services by default. It now starts the sensor bridge. For controllers that need the old `/mavros/*` topics or services, install `ros-jazzy-mavros-msgs` and add `--ros2-mavros-compat`. For an external MAVROS node, keep `--ros2-real-pkg-compat`. The flags are mutually exclusive.

In new code, start the simulator with `uuv_mujoco.sitl.simulation` or use `uuv_mujoco.mavsdk_client.connect_ardusub` to connect to the MAVLink port of an existing ArduSub instance. Give each client a distinct port. The client supports manual commands and status queries. Some older services have no direct equivalent. Record the active topics when comparing benchmarks.

## Compatibility policy

| Status | Expectations |
| --- | --- |
| Experimental | Behavior and failure conditions are under evaluation. |
| Stable | Preserve the documented calling conventions and units. |
| Deprecated | Announce the replacement and planned retirement version. Keep testing existing calls. |
| Legacy | Preserve the baseline commit and settings needed to reproduce earlier experiments. |
| Removed | Identify the last supported version and the replacement. |

## Changing a public interface

1. Register Python modules with `::: package.module` in `docx/api/python.md`. Add C++ header directories and file patterns to MkDoxy in `mkdocs.yml`. Update the Makefile preview watch paths when adding a directory.
2. Document public functions and classes in the source. Regenerate the baseline with `make docs-api` and review `git diff -- docx/api/signatures.json`.
3. For a changed or removed entry, record affected calls, alternatives, unit conversions, retirement dates and verification commands in the change history below. Explain why existing calls still work when applicable.
4. When moving a page, map the old path to the new one under `redirect_maps` in `mkdocs.yml`. Preserve permanent URLs for historical versions.
5. Run `make docs-check BASE=origin/main`. Include code, comments, the baseline and migration notes in the same change.

The check covers registered Python classes, public fields, functions and methods, plus public C++ function declarations.
Changes to physics equations, coordinate frames and voltage interpolation can leave signatures intact. Review these changes and add numerical tests.

## Change history

### Simulator-only branch

- In C++, use `#include "depth_conversion.hpp"` and `uuv_sim::pose_z_to_positive_down_depth`. The [full version](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/tree/legacy) retains competition code and headers in the `auv_buoy_vision_control` namespace. Argument order, units and sign handling are unchanged.
- Import the corresponding `sim.contracts` submodule directly in place of `bridge.sitl_contract`. The full version retains unused GUI readiness indicators, competition contact materials, older SLAM evaluation and input checks, experiment-specific sensor settings and geometry for unmounted sonar. The simulator keeps the Ping360 model and messages.
- Run `make docs-check BASE=origin/legacy` to compare APIs and `make test` to check thruster and sensor behavior.

### Standalone BlueROV2 layout

The [original project](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/tree/89000c154978aa106a6b4eccedf40ad01f8aa735) preserves competition control, perception and training, the previous GUI and earlier experiments. Use that commit for historical reproduction.

| Previous path or behavior | Current equivalent |
| --- | --- |
| `uuv_mujoco/current/run_uuv_mujoco.py` | `make run` or `uuv_mujoco/run_uuv_mujoco.py` |
| Pool with competition missions | Default BlueROV2 pool and a separate DFKI replay scene |
| `rospkg/src/` | Build only the three message packages in `ros2/src/` |
| Eight thrusters and competition vehicle sensor locations | Six BlueROV2 thrusters and sensor locations from MJCF |
| Standalone fallback when ROS 2 initialization fails | Exit with an error when `--ros2` was requested explicitly |
| Earlier physics and bridge documentation | Run `make docs-check` to check public APIs and links |

Verify startup with `make test` and `make headless ARGS="--steps 2000"`.

### Automated documentation

Existing calls and experiment paths from `24708fee09` remain valid. No configuration changes are required.
Start at `docx/index.md`. The site redirects `reference/` to the Python API.

## Newton and Zenoh experiments

Existing commands still work. Use `make research` for CPU integration and native transport of the four sensor streams. The initial vehicle position and both acoustic sensor mounts changed in the research pool. See [experimental conditions](architecture.md) for coordinate-dependent runs and pressure sensor density settings.

### Independent motor calculation after ff51c74

Run with `PYTHONPATH=uuv_mujoco .venv/bin/python`. Existing actuator and battery
entry points are unchanged. To evaluate a single motor without a simulation,
use the same measured voltage surface and pass signed RPM between steps.

~~~python
from physics.t200 import T200

motor = T200()
rpm = 0.0
for pwm in (1500, 1700, 1700, 1300):
    sample = motor.step(pwm, 14.8, 0.01, rpm, immersion=1.0)
    rpm = sample.rpm
    print(rpm, sample.thrust_n, sample.reaction_torque_nm, sample.current_a, sample.power_w)
~~~

The standalone axis follows native PWM. Apply mounting direction once when
converting to a vehicle frame. The adapter handles clipping, site geometry and
air scaling. Reaction torque is signed about the thrust axis. Its gain defaults
to zero. Inflow is off by default. The 40/60 ms acceleration/braking times
remain assumptions. Electrical estimates use rotor-equivalent command, even
in air. Run `python -m pytest tests/test_t200.py` to check the extraction.
