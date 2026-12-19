# UUV-SIM · BlueROV2 Standard

Simulate a six-thruster BlueROV2 Standard in a 10 × 5 × 5 m pool. The default CPU solver is Newton 1.9.0 SolverMuJoCo with MuJoCo 4.1.0. Each thruster uses a T200 model. You can run the vehicle on its own, connect a local ArduSub flight controller, or replay recorded motor commands.

## Quick start without SITL

On Ubuntu 24.04, install Python 3.12, Make and Python venv. From the repository root, run one second of simulated time without a display, ROS 2 or flight firmware.

```bash
make setup
make headless ARGS="--steps 2000"
```

The default pool uses a 0.5 ms physics step. The DFKI replay scene uses 1 ms. Use `make run` to open the MuJoCo viewer or `make headless` to run until Ctrl+C.

| Task | Where to start |
| --- | --- |
| Pilot the six-thruster CAD model | [Local ArduSub and web instruments](#pilot-bluerov2-with-mujoco-viewer-and-web-instruments) |
| Compare the simulation with recordings | [DFKI replay and Real2Sim](#dfki-replay-and-real2sim) |
| Bring your own vehicle geometry and bags | [Import and calibration](#import-a-vehicle-and-calibrate-it) |
| Choose a CPU solver or use CUDA | [Engine selection](#engine-selection) |
| Connect an application | [MAVSDK](#run-ardusub-sitl-with-mavsdk) or the [ROS 2 bridge](#optional-ros-2-sensor-bridge) |

See the [installation and release notes](docx/validation/blue-standard-release.md) for tested configurations and known limits.

## Pilot BlueROV2 with MuJoCo Viewer and web instruments

On Ubuntu, set `ARDUPILOT_ROOT` to the ArduPilot checkout where you built ArduSub SITL. Run the first two commands once to install dependencies.

```bash
make setup
make blue-setup
export ARDUPILOT_ROOT=/path/to/ardupilot
make blue
```

`make blue` opens a local MuJoCo Viewer window for the [six-motor CAD model](docx/validation/bluerov2-cad.md). The browser opens on **Instruments**. Both displays follow a single simulation. The viewer has its own camera. Closing it leaves the web station running. On hosts without a display the instruments remain available. Use `make blue DEVICE=cuda GRAPH=1` for CUDA Graph or `make blue ARGS="--profile bluerov2_cad_fine"` for the finer buoyancy grid.

[Open the control station](http://127.0.0.1:8765/) and wait for **Disarmed** and **Zenoh 4/4**. Select **Start control** to arm the dedicated SITL instance.

- Use the left stick to move up or down and turn left or right.
- Use the right stick to move forward, backward or sideways.
- Release a stick to center it. Select **Stop & disarm** or press **Esc** to disarm. The vehicle may still drift due to momentum or buoyancy.

**Instruments** shows attitude, horizontal velocity and Ping360 scan bearing. Select signals and time windows to compare readings at the same instant.
**Motion tests** checks both directions on five axes, including roll. See [controls and validation](docx/communication.md#viser) for input limits and data sources.

![Separate MuJoCo Viewer tracking the simulated BlueROV2](docx/validation/station-mujoco.png)

![Web dashboard with manual controls, six thrusters and live sensor plots](docx/validation/station-instruments.png)

For browser 3D, install `make viser-setup` before launch. Select **Viser 3D** in the web station or run `make blue ARGS="--viewer viser"` on a remote host. Use `make blue ARGS="--viewer none"` for instruments without a local window. The existing `make viser` shortcut starts the web 3D view with the original CFD profile.

## DFKI replay and Real2Sim

Download the [DFKI recordings](https://zenodo.org/records/17360027) separately. Keep the recordings used for calibration separate from evaluation data. Inspect the available replay options with `.venv/bin/python uuv_mujoco/real2sim/real2sim_auto.py --help`.

- **Vehicle dynamics.** Replay measured motor PWM and voltage to compare the simulated motion with the recorded motion. Use the same initial state, actuator timing and evaluation interval for each solver. See [recorded motion](docx/validation/bluerov2-cad.md#recorded-motion) and the [30-second replay](docx/validation/bluerov2-cad.md#thirty-second-replay-with-a-frozen-fit).
- **Controller response.** In a live SITL run, the firmware generates motor outputs from pilot commands and simulated sensors. Inspect command timing and PWM alongside motion. The [controller tests](docx/validation/blue-standard-phased.md#controller-process) document the firmware builds and interruption behavior.

For a measured start, check that the tracking point, coordinate frame and clock match your scene. Follow the [DFKI tracking example](docx/validation/bluerov2-cad.md#dfki-tracking-start) and choose how to sample [recorded voltage](docx/validation/bluerov2-cad.md#voltage-sampling-for-recorded-motion). For firmware replay, check the [JSON sensor clock](docx/communication.md#fixed-rate-json-sensor-replay).

The [matched Stonefish comparison](docx/validation/bluerov2-cad.md#matched-standard-six-open-loop-regression) reports errors and the number of runs that reached each horizon. Both models reached 5 seconds on all 12 starts and 30 seconds on six paired starts. Use the [archive checker](docx/validation/bluerov2-cad.md#verify-a-local-archive) to verify a completed study. Its fitted profiles are opt-in.

The [archived evaluation](docx/validation/real2sim-score.md) scores relative depth and body angular rates. Position and linear velocity comparisons require a corresponding motion reference. The [UT27 study](docx/validation/ut27-follow-up.md) reports a shorter-horizon depth improvement on previously analyzed data. That fit remains experimental.

## Import a vehicle and calibrate it

Select **Calibration** or run `make viser ARGS="--calibration-only"` to work offline. Choose **Create from model and bags** to assemble an input folder and review missing physical data. The [vehicle import guide](docx/vehicle-lab.md) covers ROS 2 bag checks, CPU calibration, optional CUDA screening and saved replays. The [six-motor example](docx/vehicle-lab.md#local-ardusub-and-viser) also supports local ArduSub control with the generated 3D model.

## Connect from a Mac over SSH

The web station listens on the Ubuntu loopback interface. Verify the server key on your first SSH connection, then run [UUV-SIM-Web.command](tools/UUV-SIM-Web.command) and enter the SSH target. To forward the port manually, substitute your username and hostname below.

```bash
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 user@ubuntu-host
```

Keep the terminal open and open the [station on your Mac](http://127.0.0.1:8765/). Optional Viser 3D uses the same tunnel. Press Ctrl+C to close the tunnel. The launcher reuses an existing tunnel. Keep the port private because it provides control access.

For the [read-only viewer](docx/validation/zenoh-view.png), run `make web-setup` and `make web` in the same Ubuntu X11 session as `make research`. Both viewers default to the same port. To run both, start Viser with `ARGS="--port 8766"` and update the SSH forward accordingly.

## Engine selection

`make run`, `make headless`, managed SITL and Viser select `newton-mujoco` for the standard pool. For a reference run, use `make headless ARGS="--engine mujoco --steps 2000"`. The older `--engine newton` selects SolverSemiImplicit. Check the [migration table](docx/migration.md#default-cpu-engine-after-d0935b1) for custom scenes and direct ROS. See the [qualification procedure](docx/communication.md#cpu-qualification) to check the installed environment.

The [CPU qualification](docx/validation/ut27-cpu.md) records missed
per-step deadlines even at an average 2 kHz. For experimental RTX execution,
use `make viser DEVICE=cuda` or `make research DEVICE=cuda ARGS="--check"`.
The station reports the execution device. CUDA uses Newton/MJWarp with
resident thrust and hull loads. `GRAPH=0` selects plain kernel launches.
The default remains CPU. Viser waits for a measured CUDA clock ratio of at least 0.8 before starting a maneuver. See [the timing and deadline results](docx/vehicle-lab.md#live-gpu-timing).
The [balanced CPU schedule](docx/validation/blue-standard-phased.md#balanced-cpu-calendar)
is opt-in. The timing study reports both computation time and late finishes
against the original clock. An average of 2,000 steps per second can still
include late steps.
Direct CUDA lost the flight-controller connection in the three
[original trials](docx/validation/ut27-gpu.md) and the follow-up attempt
on the test host. For independent vehicle simulation,
use `make research DEVICE=cuda WORLDS=32 ARGS="--steps 2000"`.

## Newton and Zenoh experiments

Set `ARDUPILOT_ROOT` and run `make setup`, `make research-setup` and `make research` in order.
In another terminal, run `.venv/bin/python tools/check_zenoh.py --seconds 10 --vehicle` to check the clock, sensor streams, battery estimates and vehicle state.
Run `make ros2-adapter` to subscribe from ROS 2. See [communication and validation](docx/communication.md) for configuration changes and command expiry tests.

Review the [runtime and sensor residuals](docx/architecture.md#newton-and-sensor-experiments) before selecting a profile. The experimental CFD profile produced higher relative depth RMSE than the baseline across the 12 evaluation windows.

## Branches and documentation

Use [main](https://github.com/UUV-SIM/mujoco-sim/tree/main) for the simulator and [feature/simulator-only](https://github.com/UUV-SIM/mujoco-sim/tree/feature/simulator-only) for ongoing development. The [legacy branch](https://github.com/UUV-SIM/mujoco-sim/tree/legacy) preserves competition code and the original runtime environment. For reproducibility, use the [historical checkout](https://github.com/UUV-SIM/mujoco-sim/tree/89000c154978aa106a6b4eccedf40ad01f8aa735) or the [previous main snapshot](https://github.com/UUV-SIM/mujoco-sim/tree/24708fee09e3d81d7f99d5eb29ba68616d51879e).

The [developer guide](docx/index.md) includes API references generated from registered Python docstrings and C++ Doxygen comments. Run `make docs-setup`, then `make docs-check BASE=origin/main`. GitHub Actions attaches the HTML site to each [Developer docs run](https://github.com/UUV-SIM/mujoco-sim/actions?query=workflow%3A%22Developer+docs%22+branch%3Afeature%2Fsimulator-only).
Write user-facing text, documentation and code comments in English. See the [contribution guidelines](AGENTS.md).

Run `make test` for regression tests. The [automation guide](context/project/automation.md) covers Git hooks and selective checks. Use `make agent-status` to inspect this checkout.

## Repository layout

| Path | Contents |
| --- | --- |
| `uuv_mujoco/run_uuv_mujoco.py` | Entry point and command-line options |
| `uuv_mujoco/scenes/` · `assets/` · `config/` | Pools, vehicle geometry, meshes, sensor models, hydrodynamic coefficients and voltage-specific T200 curves |
| `uuv_mujoco/physics/` · `sim/` | Thruster layout, fluid forces, physics stepping and MuJoCo viewer |
| `uuv_mujoco/station/` | Browser controls, instruments and live plots |
| `uuv_mujoco/bridge/` · `ros2/` | Sensor output, SITL communication, optional ROS 2 messages and MAVROS configuration |
| `uuv_mujoco/real2sim/` | DFKI preprocessing, model estimation and held-out replay |
| `tests/` · `docx/` · `tools/` | Regression tests, [developer documentation](docx/index.md) and API checks |

## Run ArduSub SITL with MAVSDK

The ArduPilot checkout must contain `build/sitl/bin/ardusub` and `Tools/autotest/default_params/sub.parm`. After `make setup`, run these commands from the project root. This path runs independently of ROS 2.

```bash
export ARDUPILOT_ROOT=/path/to/ardupilot
make sitl-setup
make sitl ARGS="--check"
make sitl
```

`--check` verifies a vehicle response without opening a window, then exits. `make sitl` starts the viewer and local firmware together.
To control the vehicle from Python, stop the previous session and use the native MAVSDK 4.5.0 bindings.

```python
import os
from uuv_mujoco.sitl import simulation

with simulation(os.environ["ARDUPILOT_ROOT"], sim_args=["--headless"]) as (sub, process):
    print(sub.read("ATTITUDE"))
    print(sub.check_link())
```

`sub.manual(x, y, z, r)` sends one normalized manual input. Neutral is `(0, 0, 0.5, 0)`. See the [API](docx/api/python.md) and [MAVROS migration guide](docx/migration.md).

## Optional ROS 2 sensor bridge

For ROS 2 Jazzy, install colcon, rclpy, the standard sensor and navigation messages and `ros-jazzy-rmw-zenoh-cpp`. Add the bridge to a MAVSDK session with `make sitl ARGS="--ros2"` or run it from a separate shell as shown below. Use the same `ROS_DOMAIN_ID` across communicating ROS 2 nodes.

```bash
make ros2-build
make ros2 ARGS="--headless --steps 4000"
```

Zenoh is the default transport. Look for `[ros2] loaded rmw_zenoh_cpp` in the log. Before starting a subscriber or MAVROS in another terminal, run `source ros2/env.bash` from the repository root and set the same domain.

For Fast DDS, run `RMW_IMPLEMENTATION=rmw_fastrtps_cpp make ros2`. On the same host, the launcher requests shared memory for Zenoh when enough space is available. Run `bash tools/compare_transport.bash` in a fresh shell to compare all three configurations and write a CSV. See [ROS 2 transport validation](docx/architecture.md#ros-2-transport-validation) for the measurement method and limitations.

For external ArduSub SITL, use the VECTORED frame and JSON interface. `make headless ARGS="--sitl"` enables the simulator link. The default servo input is UDP 9002. Start the firmware and QGroundControl separately. To include ROS 2, run `make ros2 ARGS="--headless --sitl"`.

## Validation scope

- The default vehicle defines IMU and Bar30 locations. Physical mounting and measurement accuracy still require independent validation for DVL and Ping360.
- Compare [matched replays and motion references](docx/validation/bluerov2-cad.md#matched-replay-and-motion-reference) before drawing conclusions about physical accuracy.
- See the [migration guide](docx/migration.md) for competition missions, YOLO, HAN, VLA and RL training, and the original GUI.
