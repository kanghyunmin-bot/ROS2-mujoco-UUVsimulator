# BlueROV2 Standard installation and release notes

## Scope

Simulator branch `feature/simulator-only`, based on `76362a8`. Use the
[run manifest](blue-standard-release.json) for versions, input and report
SHA-256 values. The six-thruster CAD station, physical parameters, motor
directions and estimator configuration remain in place. This qualification
uses local simulations and existing recordings only.

## User impact

- The [optional cyclic schedule](blue-standard-scheduling.md) adds a shadow
  comparison and a static release table for local Standard SITL. The original
  scheduler remains the default. No measured replacement met every gate.

- The managed Newton startup allows extra time for the first heartbeat.
  Immediate sensor delivery remains the default. See [timing, dropout and
  sustained operation](blue-standard-timing.md).
- The optional 2 kHz clock and MAVROS boot-time overlay fix repeated fused
  stamps in the tested application path. Keep the original time mode for
  other applications until their consumers have been checked.
- [Viewer and control tests](blue-standard-display.md) cover the independent
  native window, instruments and optional compact browser mesh.
- [Calibration](blue-standard-calibration.md) stays offline. See the
  [CPU and CUDA tests](blue-standard-worlds.md) and
  [reduced engine replay](blue-standard-platforms.md) for numerical limits.

## Reproduce the installation

Use separate clean checkouts on Ubuntu 24.04 x86-64 with Python 3.12, venv,
Git, Make, OpenGL and GLFW. The tested GPU was an RTX 5080 with the host
NVIDIA driver. Run from the checkout root. Use a new terminal and checkout
for CUDA, without the CPU visibility restriction. Keep the CAD assets,
scene XML, T200 data and profile JSON in the tree.

```bash
make setup
CUDA_VISIBLE_DEVICES="" make headless DEVICE=cpu GRAPH=0 ARGS="--profile bluerov2_cad --engine newton-mujoco --steps 2000"
# In the GPU checkout after make setup
make headless DEVICE=cuda GRAPH=1 ARGS="--profile bluerov2_cad --engine newton-mujoco --steps 2000"
make blue-setup
make viser-setup
.venv/bin/python -m pip check
```

For a local ArduSub build, use a dedicated ArduPilot checkout at
`6271e15bd4a2ef81a0f4ead439cb18188763c271` with the pinned submodules.
Set `ARDUPILOT_ROOT` to that checkout. Use the SITL build dependencies
(GCC, Python, Waf, pymavlink dependencies and future). The tested build
used GCC 11.4, Python 3.10, future 1.0.0 and the recorded Humble image
with networking off and the source mounted writable. It produced a separate
binary from the one in the archived Humble fixture.

```bash
(
    cd "$ARDUPILOT_ROOT" || exit 1
    git submodule update --init --recursive
    ./waf configure --board sitl --no-submodule-update && ./waf sub -j8
    sha256sum build/sitl/bin/ardusub
)
export ROS2_UUV_SITL_LOOPBACK_ONLY=1
make blue
```

Open the local station at `http://127.0.0.1:8765`. Wait for Ready. Check
both signs of surge, sway, vertical motion and yaw, release to neutral and
disarm. Close the native window, verify web control and then stop the
station with Ctrl+C. For remote 3D use `make blue DEVICE=cuda GRAPH=1 ARGS="--viewer viser"`.
The optional `UUV_VISER_COMPACT=1` changes only visual geometry. For a
headless host use `make blue ARGS="--viewer none"`.

### Jazzy and Humble

For read-only Jazzy telemetry install ROS 2 Jazzy with rosgraph, sensor,
geometry, geographic and MAVROS messages, rmw_zenoh_cpp and its vendor
library. The test extracted the four packages in the manifest with
`dpkg-deb -x PACKAGE .venv/ros-pkgs/extracted`. With the station disarmed,
start the adapter in a second terminal and check it from a third.

```bash
ROS_DOMAIN_ID=119 make ros2-adapter ARGS="--zenoh-port 7550"
# Third terminal
source ros2/env.bash
ROS_DOMAIN_ID=119 .venv/bin/python tools/check_ros_adapter.py
```

Stop the checker and adapter before stopping the station. Use SIGTERM
for an unattended adapter. For the separate Humble graph, stop the
station first. Supply Docker, the exact local image, a prebuilt KMU26
workspace in `HUMBLE_WORKSPACE` and the archived ArduPilot tree in
`ARDUPILOT_ROOT`. The external builds are not distributed here. The
fixture checks the image and eleven inputs before running, then rechecks
the files after shutdown. Use a fresh output path, free loopback ports
and an unused domain 112. Never bypass a hash mismatch.

```bash
d=$(mktemp -d)
bash tools/blue_humble/run.sh "$d/cpu" cpu 50 48
bash tools/blue_humble/run.sh "$d/cuda" cuda 50 48
```

Inspect `audit.json` for each run. A successful command alone does not
qualify timing. The window begins at 14 simulated seconds. Use 120 or
600 instead of 50 for sustained operation. The fixture owns launch,
local Joy input, interruption, neutral, disarm and teardown. It enables
the tick grid and boot-time overlay for the pinned 4.8 setup.

## Verification and limitations

The [manifest](blue-standard-release.json) records the available combinations.
The original sustained runs missed the 0.5 ms target on both devices.
DVL twist forwarding showed gaps despite continuing driver traffic.
ArduSub 4.5.7 held an active simulated command during the interruption.
Keep it out of outage-sensitive tests. No independent physical validation,
full external platform ranking or remote display latency claim is included.

If the viewer is absent check the display and OpenGL context. If the
heartbeat times out check the executable path, UDP ownership and startup
log. For missing telemetry check port 7550, the domain, RMW selection
and the single clock publisher. Stop only processes owned by the session.
To roll back, stop the fixture, unset `UUV_VISER_COMPACT` and
`UUV_SITL_TICK_CLOCK`, omit the boot override and use a separate checkout
of `76362a8` with its own environment. Keep the original logs and EEPROM
files separate.
