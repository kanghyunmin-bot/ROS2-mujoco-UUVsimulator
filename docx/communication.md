# BlueROV2 communication and validation

The default experiment runs on Ubuntu without ROS 2. To connect ROS 2 algorithms, a separate process converts measurements to ROS messages. Sensors and ArduSub continue running when that process exits.

## Start a session

Run the BlueROV2 Standard pool with local ArduSub SITL from the repository root.

```bash
export ARDUPILOT_ROOT=/path/to/ardupilot
make setup
make research-setup
make research ARGS="--headless"
```

Run the read-only check in a second terminal.

```bash
.venv/bin/python tools/check_zenoh.py --seconds 10 --vehicle
```

The check assumes continuous operation with returns from the pool floor and walls. It fails on backward time jumps, sequence gaps, nonfinite values, lost bottom lock, malformed sensor fields or inconsistent battery power. Successful reception alone cannot establish agreement with hardware.

## Implementation and acceptance criteria

| Stage | Behavior | Verification |
| --- | --- | --- |
| 1. Isolate the core | `SensorRuntime` manages sensors and SITL. The existing `Ros2Bridge` is optional. | Run `tests/test_sensor_runtime.py` with ROS imports blocked. |
| 2. Share time and power estimates | Components share physics time and T200 current estimates. | Check backward jumps, integration and missing values in `tests/test_clock_config.py` and `tests/test_battery_estimate.py`. |
| 3. Enable two-way communication | Support Ping360 configuration and acknowledgments, ArduSub state and optional manual commands. | Run `make transport-check` on a separate SITL instance. Check configuration changes, duplicate rejection and return to neutral. |
| 4. Connect ROS 2 | Forward Zenoh data from the same session to ROS 2 nodes. | Check the topics below with a separate subscriber and repeat the native checks after stopping the adapter. |
| 5. Validate on hardware | Align voltage, current and device timestamps for each vehicle. | Report energy error in Wh, time offset and drift on independent recordings. Hardware validation is pending. |

## Data sources and time

The physics loop updates sensors through direct function calls. Public sensor packets carry only measurements supplied by the models. The controller connects to ArduSub using MAVSDK and MAVLink. ArduSub exchanges data with the physics engine over JSON/UDP. Both links remain active regardless of the number of Zenoh subscribers.

The default endpoint is `tcp/127.0.0.1:7448`. Prefix each key with `uuv/bluerov2/`. The rates below are targets for the default pool. Each publisher assigns an independent `seq` to each stream.

| Key | Clock and target rate | Payload |
| --- | --- | --- |
| `clock` | Simulation, 100 Hz | Integer physics time in nanoseconds (`sim_ns`) and backward time jump count (`epoch`) |
| `imu` | Simulation, 50 Hz | Angular velocity (rad/s) and linear acceleration (m/s²) in the forward-left-up (FLU) frame |
| `bar30` | Simulation, 10 Hz | Absolute pressure (Pa) |
| `dvl` | Simulation, 10 Hz | A50 velocity in the forward-right-down (FRD) frame (m/s), altitude (m) and `valid`. Velocity and altitude are null without bottom lock. |
| `ping360` | Device cycle, about 100 Hz by default | Angle from 0 to 399 grad and echo intensity by range bin |
| `battery` | Simulation, 1 Hz | Voltage (V), discharge current (A), power (W), accumulated Ah and Wh, charge fraction, validity and voltage source |
| `vehicle` | Host, about 5 Hz | MAVSDK HEARTBEAT from managed SITL, including connection, system ID, arming state, mode and manual input status |

`capture_s` is the sensor measurement time. IMU, Bar30 and DVL also report `arrival_s`, the time when the model delivered the packet. Both fields use simulation seconds. Ping360 has no separate arrival timestamp. Simulation time stops when physics pauses. A reset that moves time backward starts a new `epoch`. Subscribers should clear interpolation buffers from the previous epoch. Restarting the process resets sequence numbers and the epoch.

`vehicle.monotonic_s` and manual command expiry use the monotonic clock on the same Ubuntu host. Commands continue to age while physics is paused. The shared simulation clock does not correct hardware clock offsets or drift across a physical FCU, DVL and other computers. Measure those separately.

### Fixed-rate JSON sensor replay

In an isolated replay with a known servo schedule, set the following variables for that process only. Keep the JSON servo input enabled (the default). Supply a valid sensor preview CSV through the existing replay loader. This example assumes a verified 400 Hz controller. Check the actual loop rate independently before using it.

```bash
export ROS2_UUV_SITL_JSON_TIMING_MODE=lockstep
export ROS2_UUV_SITL_SENSOR_REPLAY_CLOCK=servo_frame
export ROS2_UUV_SITL_SENSOR_REPLAY_IMMEDIATE_REPLY=1
export ROS2_UUV_SITL_SENSOR_REPLAY_SERVO_HZ=400
```

Each received servo count must advance by one, including across the first RC edge. Repeats, gaps, resets, counter wrap and headers more than 1 Hz from the declared rate stop this strict replay. The transport latches the first failure in `servo_clock_error` and blocks subsequent polls and replies. Restart from a clean session after a discontinuity. An adjacent nominal rate can occur in lockstep. The status retains the received `json_frame_rate_hz` and adds `servo_clock_hz` for the declared rate. Payload timestamps start at zero on the first count. Delayed RC input, pre-roll and time offsets affect the sample selection only. Preview interpolation remains offline and may use two bracketing measurements.

When the rate is unset, the default clock remains `sim_time`. The existing `servo_frame` option still derives time from the header unless a rate is declared. This setting does not tune the controller or change physics stepping.

## Write paths

### Ping360

Publish JSON such as `{"seq":1,"requested_range_m":3.0,"gain_setting":1,"num_steps":2}` to `config/ping360`. Include at least one setting. Reconfiguration restarts the scan. The default limits are 0.75–50 m for range, 0–2 for gain and 1–10 for the angular step. The active configuration determines the actual limits.

At the next sensor update, the simulator applies the settings and publishes `request_seq`, `ok`, the timestamp and the applied values or rejection reason to `ack/ping360`. The inbox holds up to eight requests. Send one request at a time and wait for its acknowledgment. The simulator rejects sequence numbers at or below the last applied value. Unsupported keys have no effect on the device.

### Manual input for local SITL

The default session has no command subscriber. Run `make research ARGS="--headless --zenoh-manual"` to forward same-host `cmd/manual` packets through MAVSDK. Each command requires an increasing integer `seq`, a `monotonic_s` value from `time.monotonic()` immediately before publication and normalized `x, y, z, r` inputs. The range is 0–1 for z and −1 to 1 for the other axes. Neutral is (0, 0, 0.5, 0). The optional `roll` field ranges from −1 to 1 and is reserved for VECTORED roll tests. The web station and motion checks enable manual input in their own sessions.

Inputs expire **250 ms after publication**. The subscriber checks about every 50 ms and attempts to send neutral when the latest input expires. A broken FCU link can prevent delivery. `last_manual_seq` identifies the last command that passed input validation. It cannot confirm that firmware executed the maneuver. This key cannot arm the vehicle or change modes. Enable it only in a trusted local test environment.

## CPU qualification

### Ubuntu results on 2026-12-14

The [measurements and test settings](validation/stage1.json) cover the six-thruster pool with the fixed CFD profile, ArduSub SITL, MAVSDK, Zenoh and Viser. The CPU solver completed 1,200,000 ticks in a 600 s wall interval after 5 s warmup. Average throughput was 2,000 Hz, RTF 1.000. The 120 five-second windows ranged from 1,980.8 to 2,019.8 Hz. Nine fell below target.

| Measurement | Result |
| --- | ---: |
| Time in the full step function, p50 / p95 / p99 | 0.350 / 0.918 / 1.204 ms |
| Steps taking more than 0.5 ms | 293,410 (24.45%) |
| Steps finishing past the scheduled deadline | 693,770 (57.81%) |
| Largest completion delay | 191.66 ms |
| Zenoh clock sequence gaps over 610.02 s | 0 of 61,003 packets |
| Manual directions with all six PWM values neutral after release | 8/8 |
| Scripted motions with sensor confirmation | 10/10 |

The simulator caught up after delays. The proposed p99 goal of 0.5 ms was missed. This is one mixed-load run with manual input, scripted motion and disarmed time. The browser rendered the 3D view during part of the run. Other verification work ran on the same host. The manual test used the station WebSocket, without a USB joystick. A separate run received eight ROS topics and continued native delivery after stopping the adapter.

| Unpaced engine | Median steps/s, three trials of 20,000 steps |
| --- | ---: |
| Native MuJoCo 3.12.0 on the earlier revision | 9,313.4 |
| Native MuJoCo 4.1.0 on the new revision | 9,625.4 |
| Newton 1.9.0 SolverMuJoCo with MuJoCo 4.1.0 | 3,096.5 |

Use `make headless ARGS="--zenoh --profile bluerov2_cfd --steps 20000 --unpaced"` and select `--engine mujoco` for the native reference. The timings exclude model loading and use no SITL or viewer. The initial revision and the upgraded revision differ in code as well as packages. The measurements do not isolate the cost of the MuJoCo version change.

### Reproduction

Use the standard pool and a local SITL instance. Use the native adapter for this check. Direct ROS is a separate compatibility mode. Run these commands in the repository root after installing the [CPU stack](architecture.md#run-the-cpu-solver).

~~~bash
export OPENBLAS_NUM_THREADS=1
make test-jazzy
make docs-check
make motion-check
make transport-check ARGS="--with-ros2 --seconds 12"
UUV_STEP_TRACE=logs/qualify.bin make viser
~~~

Use a fresh trace path. Wait until the station is ready, then run the following in another terminal. The test operates the simulator's manual controls and completes the ten motion tests. Keep the operator controls idle during this test.

~~~bash
.venv/bin/python -m tools.check_station --motion --seconds 610 --report logs/station.json
.venv/bin/python tools/step_report.py logs/qualify.bin --warmup 5 --seconds 600
~~~

Check the output, then stop the station with Ctrl+C. The trace records scheduled, start and finish times on the same monotonic clock, followed by the timestep. It writes complete 1,024-step blocks of native float64 values. The report counts completed steps in a fixed wall interval. A computation over budget takes longer than the timestep. A late finish occurs after the scheduled deadline and includes accumulated lag. The station client checks the 100 Hz Zenoh clock separately. Repeat three times per configuration for a publication comparison.

In a virtual desktop with no hardware WebGL, the instrument panel can still run. A dedicated Chrome window with `--use-gl=angle --use-angle=swiftshader` rendered the 3D view in the Ubuntu remote session. This uses software graphics.

## Viser

Run `make setup` and `make blue-setup` once. Set `ARDUPILOT_ROOT` to the root of the built ArduPilot checkout. Use `make blue` for the local station or `make motion-check` for the terminal tests. Both commands select SolverMuJoCo by default. Add `ARGS="--engine newton"` to reproduce the original semi-implicit path. The GUI and terminal tests have separate processes and ports.

| Command | Ubuntu window | Initial browser view | Profile |
| --- | --- | --- | --- |
| `make blue` | MuJoCo Viewer | Instruments | CAD |
| `make blue ARGS="--viewer none"` | None | Instruments | CAD |
| `make blue ARGS="--viewer viser"` | None | Viser 3D | CAD |
| `make viser` | None | Viser 3D | CFD |

The [MuJoCo window](validation/station-mujoco.png) follows the vehicle even when the browser is closed. It receives private render frames from the same simulation as the [web station](validation/station-instruments.png). Its camera and local UI cannot command the simulated vehicle. A slow display may skip frames. Closing the viewer leaves the simulator and web station running. Use **Stop & disarm** in the browser before terminating the station with Ctrl+C. If a display is unavailable, the station continues with web instruments.

| Session | SITL instance | SDK UDP | JSON UDP | Zenoh TCP | Browser TCP |
| --- | --- | --- | --- | --- | --- |
| Web station | 75 | 14642 | 9106, 9107 | 7550 | 8765 |
| Motion check | 74 | 14641 | 9104, 9105 | 7549 | None |

Open `http://127.0.0.1:8765/` and wait for the station to become ready. Use SSH local forwarding on a Mac. Selecting **Start control** gives that browser window control. Other windows can monitor the session and request a stop. Motion tests and manual control are mutually exclusive.

Run `make viser-setup` before launching the station to enable the optional [**Viser 3D** tab](validation/station-viser.png). Select **Instruments** to disconnect that browser's 3D client. Each new page uses the selected launch mode. The Viser server starts on demand on a separate loopback port. A single SSH forward on port 8765 carries controls and 3D to the remote browser. Connected Viser clients share camera and trail settings. The native camera is independent.

With the MuJoCo window open on a virtual X11 display, local CAD trials passed eight stick directions on CPU and CUDA Graph. The CPU trial also passed ten motion tests. All six channels returned to neutral and SITL disarmed. The four measured Zenoh sensor streams and clock had no observed sequence gaps during these checks. After closing the native window, a browser-initiated Forward test still completed and disarmed. These are functional checks. See the [separate timing trials](validation/bluerov2-cad.md#application-timing-and-qualification-limits) for performance limits.

### Manual control

| Stick | Up and down | Left and right |
| --- | --- | --- |
| Left | Ascend and descend | Yaw left and right |
| Right | Move forward and backward | Move sideways left and right |

Use a mouse or touch pointer. **Gain** ranges from 10% to 100% and defaults to 60%. At 100%, surge and sway each span ±0.46, heave spans 0.5 ± 0.17 and yaw spans ±0.37. Manual sticks do not command roll.

Release a stick to center its axes. Select **Center sticks** to neutralize all axes. Select **Stop & disarm** or press Esc to disarm. **Pause plots** freezes only the charts.

The browser echoes a server timestamp with each input. The station discards inputs at least 250 ms old and timestamps from earlier sequences. With no valid input for 250 ms it sends neutral. It requests disarming after 1 s of lost communication or 30 s with the sticks centered. Closing the controlling window cancels active manual control or tests. These controls are for local simulation only.

### Instruments and plots

- T1–T6 correspond to front right (FR), front left (FL), rear right (RR), rear left (RL), vertical right (VR) and vertical left (VL). Bars show signed thrust applied by the model in newtons. All channels share a scale determined by the largest absolute thrust. PWM comes from `SERVO_OUTPUT_RAW` in µs, requested from ArduSub at 20 Hz. Estimated power updates at 1 Hz and can lag the thrust display.
- The attitude indicator uses ArduSub `ATTITUDE`. The horizontal velocity gauge shows valid forward and rightward DVL velocity. The Ping360 sector indicates the current scan direction only. It carries no sonar intensity image.
- DVL, IMU and Bar30 plots follow sensor capture time. The displayed rate tracks changes in received message sequence numbers at the server. Select 10, 30 or 60 s and hover to compare signals at the same instant. DVL speed and altitude show missing values when bottom lock is lost.

See [manual control](validation/station-manual.jpg) and [the 3D pool](validation/station-3d.jpg). On 2026-12-14, we tested four directions on each stick in Chrome at 60% gain. Each of the eight inputs lasted about 0.75 s. At 0.35 s after release, all six PWM channels read 1500 µs in all eight trials. The [thrust and PWM records](validation/stick-check.json) are point samples. They provide no upper bound on response latency.

### Measurement paths

Manual input travels through Zenoh, MAVSDK and ArduSub SITL to PWM over JSON. The IMU, Bar30, DVL and Ping360 panels use Zenoh measurements. **Zenoh 4/4** indicates recent reception on all four topics. Invalid DVL readings leave speed and altitude blank. Power is a thruster model estimate. Arming and disarming are limited to local SITL and checked against the command acknowledgment and FCU heartbeat.

Rendering and displacement scoring use physics state received over a dedicated socket. The renderer samples pose and motor joint angles at 25 Hz to draw the original MJCF meshes. The yellow line traces the simulated vehicle center. This state never replaces missing sensor readings or supplies navigation inputs.

### Motion test criteria

The BlueROV2 Standard VECTORED mixer supports bidirectional tests for surge, sway, heave, yaw and roll. Pitch is recorded as a passive response. Each motion button commands a 1.15–1.55 s pulse. **Run all 10 tests** inserts 2.4 s of neutral input between maneuvers. Displacements are relative to the starting pose of each interval. Rightward translation, ascent, right yaw and right roll are positive.

- Measured duration must be within 0.20 s of the command. Sampled frames must be free of contacts.
- **Each** of the four horizontal or two vertical thrusters involved must exceed both 25 µs peak PWM deviation from neutral and 0.25 N peak absolute thrust.
- Travel in the requested direction must exceed 5 cm for translation or 3° for rotation. At least five DVL or IMU samples are required. After excluding the first third, the median in the commanded direction must exceed 0.02 m/s or 0.02 rad/s, respectively.

### Runs on 2026-12-14

The tests used ArduPilot `6271e15bd4`, MuJoCo 3.12.0, Newton 1.9.0, Viser 1.1.1 and the `bluerov2_cfd` profile. Values were measured within each commanded interval. Agreement with hardware and computational performance require separate evaluations.

| Run | Passed | Forward (m) | Right (m) | Up (m) | Right yaw (°) | Right roll (°) | Peak absolute pitch (°) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [MuJoCo](validation/motion-mujoco.json) | 10/10 | 0.594 | 0.480 | 0.202 | 39.821 | 18.608 | 4.904 |
| [Newton CPU](validation/motion-newton.json) | 10/10 | 0.610 | 0.480 | 0.200 | 39.472 | 18.493 | 4.903 |
| [SSH · Viser · MuJoCo](validation/viser-mujoco.json) | 10/10 | 0.599 | 0.488 | 0.204 | 39.821 | 18.259 | 4.903 |

See the [original motion test screen](validation/viser.jpg) and the linked JSON results. New runs write `logs/motion-<engine>.json` and `logs/viser-<engine>.json`. Interrupted tests preserve the previous complete record. Wall-clock command scheduling can cause small variations in displacement across runs.

### Independent sensor trial

On 2026-12-14, the experimental CPU **Newton SolverMuJoCo** engine ran BlueROV2 Standard in the pool with ArduSub SITL `6271e15bd4`, MAVSDK, Zenoh and the fixed `bluerov2_cfd` profile. Both the source scene and the converted solver had zero XML sensor channels. See the [installation and frame conventions](architecture.md#mounted-sensors-on-the-cpu-solver).

[Watch the 14 s replay](validation/BlueROV2-motion.mp4) or inspect the [per-command results and timing windows](validation/motion-newton-mujoco.json). The replay renders the 350 recorded pose frames at 25 fps with the latest received sensor readings. It omits neutral intervals. The contact count is sampled at the display cadence.

| Command pair | Travel or angle | Median DVL or gyro response |
| --- | --- | --- |
| Forward / reverse | +0.599 / −0.534 m | +0.523 / −0.507 m/s |
| Right / left | +0.488 / −0.435 m | +0.397 / −0.396 m/s |
| Up / down | +0.188 / −0.189 m | +0.194 / −0.218 m/s |
| Right / left yaw | +37.69 / −38.74° | +0.617 / −0.611 rad/s |
| Right / left roll | +17.90 / −18.17° | +0.311 / −0.304 rad/s |

All ten commands passed the criteria above. Bar30 pressure fell 1,600 Pa during ascent and rose 1,740 Pa during descent. The vehicle disarmed at the end. Pitch was passive.

The 0.5 ms physics step targets 2,000 steps/s. Across ten consecutive 5 s windows of the motion bench, the mean rate was 1,985.88 steps/s (estimated RTF 0.993), ranging from 1,964.5 to 2,012.1 steps/s. The lowest window missed the target. The first integration trial averaged 1,803.27 steps/s before removing repeated scalar and array work and separating native deliveries from ROS formatting. These short runs include the controller and sensors. They establish neither a deadline guarantee nor a hardware accuracy bound.

In a separate disarmed run, the Jazzy adapter received eight topics. Over the next 10 wall seconds with the adapter stopped, an independent Zenoh client received 495 IMU, 99 Bar30, 99 A50, 987 Ping360, 990 clock, 10 battery and 50 vehicle packets. All 99 DVL packets had lock. The sonar covered 400 angles. No sequence gaps were detected.

## Battery estimate

The estimator uses PWM corresponding to the T200 rotational response and the current curve at the selected voltage. It sums current across thrusters and optionally includes auxiliary power. It integrates current and power over simulation time using the trapezoidal rule. The default CFD profile sets voltage to 14.8 V. The model omits voltage sag, temperature, aging and load-dependent effective capacity.

| Environment variable | Meaning | If unset |
| --- | --- | --- |
| `UUV_BATTERY_CAPACITY_AH` | Effective pack capacity (Ah) | Charge fraction unknown |
| `UUV_BATTERY_INITIAL_SOC` | Initial state of charge from 0 to 1 | Charge fraction unknown |
| `UUV_BATTERY_AUX_W` | Computer, sensor and other auxiliary loads (W) | Assume 0 W |

Without an available current curve the estimator reports `valid=false`. Missing capacity or initial charge yields `soc_fraction=null`. Disregard cumulative values and remaining charge after gaps in the data. Discharge current is positive in native packets and negative in ROS `BatteryState`. ROS uses NaN for unknown charge.

## Connect ROS 2 to the same session

On Ubuntu with ROS 2 Jazzy and `rmw_zenoh_cpp`, run the following command in another terminal. Match `ROS_DOMAIN_ID` to the consuming nodes. Use only the adapter to observe the same vehicle because `make ros2` starts a separate simulation.

```bash
ROS_DOMAIN_ID=187 make ros2-adapter
```

If another node already publishes a clock in that domain, the adapter exits. Check that the time bases agree before using `ARGS="--no-clock"` or use another domain. Set `use_sim_time=true` on nodes that need simulation time. If you changed the Zenoh port, pass the corresponding value, for example `ARGS="--zenoh-port 7548"`.

| Topic | Message | Interpretation |
| --- | --- | --- |
| `/clock` | Clock | Latest value only, best effort |
| `/imu/data` | Imu | Measurement timestamp, orientation unavailable |
| `/bar30/pressure_pa` | Float32 | Absolute pressure, header omitted for compatibility |
| `/bar30/fluid_pressure` | FluidPressure | Optional absolute Pa at capture time in `bar30_link` |
| `/dvl/velocity` | TwistStamped | Measured velocity converted to FLU, angular velocity unavailable |
| `/dvl/altitude` | Range | Valid altitude above the bottom only |
| `/battery` | BatteryState | Model estimate, unsupported fields set to NaN |
| `/uuv/vehicle` | String | ArduSub link state as JSON |
| `/uuv/ping360/echo` | String | Echo intensity as JSON, separate from the previous SonarEcho format |

By default the A50 aligns with the body. For a rotated installation, set `ROS2_UUV_DVL_FRAME_ROLL_DEG`, `ROS2_UUV_DVL_FRAME_PITCH_DEG` and `ROS2_UUV_DVL_FRAME_YAW_DEG` identically in both processes. DVL topics stop updating when bottom lock is lost. Consumers must check freshness. The adapter is read only. See [compatibility options](migration.md) for existing MAVROS services and topics.

### Local package checks

Use `make ros2-adapter ARGS="--package-pressure"` with the simulator already listening. This preserves the Float32 output and adds absolute pressure with the Bar30 capture stamp. Invalid or zero capture times cannot start the stamped stream. Remap the input of the pressure converter with `-r /mavros/imu/static_pressure:=/bar30/fluid_pressure`. Keep the FCU's pressure and fused IMU publishers separate. The adapter never synthesizes an attitude.

For the Standard CAD mount, enable the A50 TCP emulator on the simulator with `ROS2_UUV_DVL_DEVICE_EMULATOR_ENABLE=1` and `ROS2_UUV_DVL_DEVICE_EMULATOR_HOST=127.0.0.1`. Use one physical driver connected to this loopback device and one static transform from `base_link` to `dvl_link` at (0, 0, −0.150) m with a roll of π. The driver and velocity bridge retain FRD. The transform converts to FLU. The independent generic velocity topic is already FLU. The Bar30 site is at (−0.15, 0.04, 0.0925) m. Confirm a valid simulation clock before accepting any driver sample. The A50 driver stamps its output at processing time, so compare its payload with the delivered sensor sample and its stamp with the downstream twist.

Set `ROS2_UUV_SITL_LOOPBACK_ONLY=1` on the simulator and use `--sitl-ip 127.0.0.1` to bind the JSON servo receiver to loopback. This flag covers that socket only. Bind the separate MAVLink endpoints and DDS to localhost as well. Before any trial, check a full parameter export using `.venv/bin/python tools/blue_package.py params.json`. The check accepts a JSON name/value map or a two-column comma-separated export. It rejects missing channels, reordered motor functions and Heavy configurations. Verify the executable hashes, motor directions and single command owner separately.

### Optional controller process

The default is `UUV_CONTROLLER=inline`. To try one independent Python process for JSON and MAVLink, select `UUV_CONTROLLER=process` in the [phased CPU fixture](validation/blue-standard-phased.md#controller-process). The simulator samples feedback at 400 Hz and polls the shared command at 2 kHz. The child owns both network endpoints. The simulator waits for each local UDP send before leaving the same feedback tick. The send count does not establish receipt by the FCU.

Use the six-motor Standard native Zenoh setup, JSON on IPv4 loopback and a passive `udpin:127.0.0.1:PORT` endpoint. Leave the direct command fallback, command endpoint, QGC relay and replay disabled. Keep managed MAVSDK sessions, the in-process ROS bridge, hardware and wall-clock ExternalNav on their existing paths. A missing worker, a failed send or an acknowledgment timeout stops the trial. Unset `UUV_CONTROLLER` to restore the usual poll thread.

The Humble test launcher accepts `UUV_HUMBLE_CLOCK=boot` to use the tick clock and MAVROS boot timestamps together on either build. The default retains the existing clock policy for each build. Check `clock_mode.txt` in the run directory for the requested mode and the effective tick flag. The 4.5.7 interruption test still fails with boot timestamps. Never infer a successful automatic stop from the final commanded shutdown.

## Reproduction and limitations

`make test` includes unit tests that run without an external simulator. `make transport-check` requires a local ArduPilot build. It uses dedicated instance 73, TCP 7548 and UDP 14640, 9102 and 9103. While disarmed, it tests one neutral command and its retransmission. It never connects to a physical vehicle. `make docs-check` checks registered public API signatures and documentation links.

On a ROS 2 host, repeat the test below. It receives eight topics in dedicated ROS domain 187, stops the adapter, then uses an independent Zenoh subscriber to recheck all seven streams.

~~~bash
make transport-check ARGS="--with-ros2 --seconds 10"
~~~

On 2026-12-13, we tested Newton CPU, BlueROV2 Standard and the experimental CFD profile on Ubuntu. In the 10 s after the configuration test, we received 500 IMU, 100 Bar30, 100 DVL, 997 Ping360, 1,000 clock, 10 battery and 50 vehicle state messages. No stream showed a sequence gap. Ping360 covered 400 directions and the DVL had bottom lock in all 100 samples.

A separate Jazzy integration test received all eight ROS topics. All seven native streams remained active after the adapter stopped. This verifies local reception only. It establishes neither a network latency bound nor physical battery accuracy or a performance advantage over other transports.

### Sustained local control and latency

For an isolated sustained trial, run
`STATION_DYNAMIC=1 bash tools/qualify_station.sh NEW_DIRECTORY mujoco 60 bluerov2_cfd`
from a committed checkout with `ARDUPILOT_ROOT` configured. Use
`newton-mujoco` for the second CPU path. This mode refreshes changing
four-axis inputs, measures the commanded interval, confirms neutral PWM
and disarms the local simulated vehicle. Keep its results separate from
the eight manual and ten automatic checks. The propulsion waveform can
drive the vehicle near the pool boundaries. This is a load test.

The publisher attaches an eight-byte unsigned big-endian monotonic send
timestamp in nanoseconds to Zenoh packets. JSON fields are unchanged.
The station auditor measures local put-to-callback delay separately from
the modeled simulation-time delay. This metric excludes encoding and
requires the same monotonic clock on both ends. During native Zenoh SITL,
the Ping360 fan uses a private scene frozen at capture. CPU runs the scan
on the next publish callback unless the A50 TCP device is enabled, in
which case both are immediate. CUDA runs the scan during the next GPU
integration, usually one 0.5 ms step later, including with the TCP device.
The A50 command and report path stays immediate. Each scan keeps its
original simulated timestamp. A publish without integration or shutdown
also drains any pending scan.
