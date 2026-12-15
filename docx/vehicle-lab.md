# Build a calibrated vehicle

Start with a rigid model, a description of the vehicle and separate ROS 2 recordings for training and evaluation. The importer generates a local simulation package, fits the model using training trials and compares the saved candidate with the starting profile. Selecting a result affects offline replay only. The installed vehicle, firmware mixer and live station profile stay unchanged.

## Try the complete workflow

From the repository root, install the simulator and Viser dependencies once. The example creates a three-thruster mesh, a nominal profile, a performance table, an SQLite training bag and an MCAP evaluation bag. All example recordings are synthetic.

```bash
make setup
make viser-setup
.venv/bin/python -m tools.vehicle_example input-demo
make viser ARGS="--calibration-only"
```

Open [Vehicle calibration](http://127.0.0.1:8765/calibration). This mode starts without a flight controller. In a running Viser station, use **Calibration** in the header. Keep this local service private. Use trusted model files on the host running the simulator.

![Calibration in the running station](validation/vehicle-lab/station-live.png)

1. Enter `input-demo` in **Vehicle data folder** and select **Inspect inputs**. Check the model size, top view, motor positions and topics. The outline projects the convex hull. The rectangle shows the generated collision bounds.
2. To resolve a topic or mount discrepancy, expand **Topic mapping and vehicle settings**. Edit the JSON and select **Apply and inspect again**. A build uses these changes without rewriting your files. Changing the input path clears them.
3. Use a new **Run name**, for example `sample-a`. Choose **CPU** and set **Fit evaluations** to 3 for a short exercise. Select **Build & calibrate**. **Stop** cancels the running job. Use another name after an interrupted run.
4. Under **Saved runs**, choose the run and select **View results**. Read the baseline and candidate RMSE in each row. Bar lengths are relative to the larger error on that row. The initial profile can win. Inspect contact warnings before using a result.
5. Use **Select vehicle** to set the offline selection and **Replay** to verify the chosen run against its stored trajectory. **Restore previous** swaps the two latest selections. A restart reloads completed runs and the selection from `logs/vehicle-lab`. Set `UUV_VEHICLE_LAB` to use another directory.

## Create an input folder from a model and bags

Use **Create from model and bags** on the calibration page. Enter a name, the local model path, and a separate `NAME=PATH` line for each training and validation recording. For meshes, specify metres per unit. Select **Create input folder** to copy the sources into `inputs/NAME` under the workspace and inspect the new folder. **Stop** cancels the current job. A template can provide measured values for the same vehicle. Recheck all copied values before fitting a different assembly.

![Input form for a synthetic six-motor example](validation/vehicle-lab/draft-example.png)

The equivalent commands below use a six-motor synthetic example. The rounded hull comes from the example STL. The importer preserves the visual mesh, projects its convex outline for the top view and uses one box for generated collisions. The example profile explicitly chooses ellipsoidal buoyancy. Existing MJCF files carry their own physical geometry.

```bash
p=.venv/bin/python
$p -m tools.vehicle_example vector-demo --vectored
$p -m tools.vehicle_draft vector-demo/model/hull.stl --name pool-six \
    --scale-m 0.001 --frame FLU --output logs/vehicle-lab/inputs/pool-six \
    --train pulse=vector-demo/bags/pulse --holdout turn=vector-demo/bags/turn \
    --template vector-demo/import.json
$p -m tools.vehicle_lab inspect logs/vehicle-lab/inputs/pool-six
```

The draft records supplied, copied, inferred and missing fields in `draft-report.json`. Unique topic matches are inferred across the recordings. A supported single-link URDF can supply mass properties. Mesh dimensions alone cannot establish mass, inertia, sensor poses, motor order or polarity. Without a template, complete the missing fields and supply the profile and motor tables before building. Keep all referenced assets local. Directory bags contribute only the metadata and listed storage files.

Audit each recording before a costly calibration. A nonzero exit with `--require-eligible` flags a blocking issue. A successful audit still needs full geometry and import checks.

```bash
$p -m tools.vehicle_bag_audit vector-demo/bags/pulse --motor-count 6 \
    --velocity-frame body_flu --curve vector-demo/config/thrusters.json \
    --output logs/vehicle-lab/pulse-audit.json --require-eligible
```

When a role has multiple candidate topics, specify `--topic attitude=/mavros/imu/data` or the corresponding role and topic from the recording. Check timestamps, sampling gaps, frames, channel counts and voltage limits. Battery terminal voltage and motor supply voltage can differ.

## Use your own recordings

Use the generated `input-demo/import.json` as the version 1 template in a new folder. Remove `synthetic` for real data. Paths are relative to that folder. Keep the model and all its assets below `model/`. A prepared version 1 `vehicle.json` package with measured CSV trials also works without conversion.

| Field | Required meaning |
| --- | --- |
| `name`, `version`, `frame` | A simple vehicle identifier, version 1 and a forward, left, up body frame (FLU). |
| `model` | A rigid MJCF scene, fixed-joint URDF or STL/OBJ mesh. For a mesh set `scale_m` to metres per model unit, for example 0.001 for mm. |
| `body` | Meshes need measured `mass_kg`, `com_m` and three body-aligned principal moments `inertia_kg_m2`. A single rigid URDF link may supply these via its inertial element. Supply aggregate data for multiple fixed links. For MJCF the scene defines the physical body, gravity and density. |
| `thrusters` | Array in RC output order. Each entry declares `name`, `kind`, `pwm_sign`, `forward_sign` and `spin_sign`. For generated scenes include `pos_m` and a unit `direction` in FLU. Existing MJCF uses its actuator sites. |
| `sensors`, `water` | Specify the pressure mount and other available sensor poses in metres and quaternion order wxyz. Supply `surface_pressure_pa`, `density_kg_m3` and `gravity_m_s2`. |
| `profile_file`, `base_profile`, `thruster_perf_file` | Supply a starting physical profile, its key and the thrust calibration table appropriate for the motors. |
| `train`, `holdout` | Distinct nonempty lists of trial IDs. Each ID normally resolves to `bags/ID`. Override locations in `bags` with local bag folders or files. Repeated measurements fail validation. |

A closed visual mesh can include flooded spaces. Its reported volume is provisional. Generated collision geometry uses one axis-aligned box. Confirm displacement, buoyancy, motor parameters and mass properties before interpreting the fit. Moving joints and general off-diagonal inertia tensors are outside this importer.

Map each role under `topics` when more than one matching message stream is present. Use exact ROS topic names, for example `{"velocity": "/body_velocity"}`. The importer uses recorder timestamps, checks header clock offsets and rejects gaps over 0.25 s.

| Role | ROS 2 message and convention |
| --- | --- |
| `rc-out` | `mavros_msgs/msg/RCOut` with the first N channels in the declared order, 1100–1900 μs |
| `pressure2` | `sensor_msgs/msg/FluidPressure` in Pa at the declared mount |
| `attitude` | `sensor_msgs/msg/Imu` with ENU orientation and angular velocity in rad/s aligned to `base_link` |
| `battery` | `sensor_msgs/msg/BatteryState` with positive voltage in V |
| `velocity` | `geometry_msgs/msg/TwistStamped` or `TwistWithCovarianceStamped` at the body origin in m/s. Set `velocity_frame` to `body_flu` for `base_link` or `body_frd` for `base_link_frd`. |

Custom fitting requires measured body velocity. The DFKI preset below supports a narrower observation set. A single recording cannot provide a separate holdout score.

## Command line and outputs

Use a new directory outside the inputs. The graphical interface starts the same command.

```bash
p=.venv/bin/python
out=logs/vehicle-lab/cli-example
$p -m tools.vehicle_lab inspect input-demo
$p -m tools.vehicle_lab build input-demo --output "$out" --jobs 2 --evaluations 3
$p -m tools.vehicle_lab replay "$out" --trial turn
$p uuv_mujoco/real2sim/real2sim_auto.py view "$out/vehicle" --trial turn --profile candidate
```

The last command opens the desktop viewer. For custom inputs retain the entire run folder including `package/` and `vehicle/`. Review `inputs.json`, `vehicle/fit.json`, `vehicle/report.json` and `comparison.svg`. The residual and horizon tables are available as CSV and JSON. The residual sign is simulation minus measurement. Horizons are exported only when the trial covers them. The service lists the run after the final `result.json` is published.

## Screen and run a custom vehicle

For the six-motor input above, choose **CUDA screening + CPU verification** or add `--device cuda` on an installed CUDA host. CPU remains the default. Both modes produce the same replay package.

```bash
p=.venv/bin/python
out=logs/vehicle-lab/pool-six-cuda
$p -m tools.vehicle_lab build logs/vehicle-lab/inputs/pool-six \
    --output "$out" --device cuda --jobs 3 --evaluations 3
$p -m tools.vehicle_lab replay "$out" --trial turn
```

The custom screen runs a 50 Hz reduced model on training windows, varying damping, yaw torque and individual motor gains. Each candidate trajectory is compared with its CPU implementation. Two proposals enter the native MuJoCo CPU training comparison alongside existing candidates. The evaluation bag stays separate. Check `cuda_screen` in `result.json` for the model, timing scope, scores and numerical differences. The kernel rate excludes input transfer, CPU checks and native replay. A matching replay measures repeatability. Physical accuracy requires suitable observations.

![Six-motor preview and saved evaluation](validation/vehicle-lab/vehicle-result.png)

### Local ArduSub and Viser

Set `ARDUPILOT_ROOT` to the ArduPilot checkout containing `build/sitl/bin/ardusub`. Each command below starts a separate local simulation. Stop the previous session before reusing these ports.

```bash
$p -m tools.vehicle_sitl "$out" --thruster-voltage 15.9 --check
$p -m tools.vehicle_sitl "$out" --thruster-voltage 15.9 --check-motion
$p -m tools.vehicle_sitl "$out" --thruster-voltage 15.9 --station
```

Open [the local station](http://127.0.0.1:8779/). **Viser 3D** displays the saved vehicle mesh and trajectory for scenes with a supported centered `pool_floor`. Scenes without the required visible mesh or floor open in **Instruments** only. **Motion tests** provides a bounded **Forward** test. In **Manual**, use **Start control**, release the sticks to center and use **Stop & disarm** or **Esc** to disarm. The generated vehicle reports IMU, pressure and DVL as **Zenoh 3/3**. Ping360 is disabled.

![Synthetic six-motor vehicle after a local browser motion check](validation/vehicle-lab/six-pool-motion.png)

This path checks saved hashes, review status, six-channel VECTORED order, force axes, moments, sensor mounting and simulated firmware parameters. It requires four horizontal and two vertical motors, an aligned IMU and a downward-facing DVL. The thrust table must support the chosen constant ESC voltage. The three-motor example remains available for offline replay. Selecting a saved vehicle never switches a running session.

On 2026-12-15 the synthetic six-motor CUDA example screened 27 profiles over 16,200 reduced steps. The maximum absolute state difference from the CPU calculation was 2.49 × 10⁻¹⁴. Native replay kept the initial profile. A fresh evaluation reproduced all 1,201 saved states exactly. The local 1.56 s forward check produced 0.7698 m of travel and median DVL speed 0.6567 m/s with zero contacts. A separate browser pulse produced 0.8015 m of travel. Both were followed by disarm. These are functional checks on synthetic inputs.

## BlueROV2 onboard preset

Set `BAGS` to the local directory of the nine [registered DFKI trials](validation/ut27-follow-up.md) with their original `source.json` files and SQLite bags. Retain this input directory for later replay. Use the CPU path as the reference.

```bash
p=.venv/bin/python
$p -m tools.vehicle_lab inspect "$BAGS"
$p -m tools.vehicle_lab build "$BAGS" --output logs/vehicle-lab/cpu-ref --jobs 4
$p -m tools.vehicle_lab build "$BAGS" --output logs/vehicle-lab/cuda-fit --device cuda --jobs 4
$p -m tools.vehicle_lab replay logs/vehicle-lab/cuda-fit --trial 7m
```

CPU evaluates 29 configurations. The optional CUDA path screens 27 Standard6 configurations across 15 identical ten-second training windows with recorded PWM and voltage. It varies heave damping, buoyancy and vertical motor gain. GPU sensor proxies omit noise, filtering and latency. Newton CPU compares the seeded prior and the highest-ranked distinct candidate with the production sensor model. It freezes the training winner before scoring four previously studied regression recordings. These recordings cannot establish independent generalization.

Check `comparison/depth.svg`, `comparison/motion.csv` and `comparison/depth-residuals.csv`. The CUDA run also records `fit/report.json` with screening ranks, CPU confirmation and aggregate vehicle steps per second. That rate covers synchronized CUDA graph execution and excludes preparation, CPU confirmation and evaluation. The onboard preset is separate from the custom vehicle screen. Both workflows leave live settings unchanged.

## Recorded workflow check

On 2026-12-15 the implementation at `c16a965` reproduced the registered DFKI result on a Ryzen 9 9950X3D and an RTX 5080. The comparison used MuJoCo 4.1.0, Newton 1.9.0, MJWarp 4.1.0 and Warp 1.20.1. Both searches selected `z0.25_b-0.005_v1.1`. The CPU and CUDA workflows exported byte-identical motion and depth tables and the same [depth RMSE and residual plot](validation/ut27-data/follow-up/depth.svg) after CPU verification.

| Check | Observation |
| --- | --- |
| Screen throughput, one pass | 4,050,000 vehicle steps in 39.189 s, or 103,346 per second. Timing began after CUDA graph capture and synchronization. No initial replay samples were discarded. |
| Largest absolute difference across 27 training candidates | 0.000468 in the normalized objective and 0.000572 m in pooled 10 s depth-change RMSE. These comparisons include different sensor models. |
| Paired 10 s regression depth-change RMSE | Standard 0.55832 m, selected 0.30075 m. The selected profile uses an initial vertical velocity estimate from preceding pressure. |
| Selected 10 s signed depth residual | Mean −0.04328 m, absolute 95th percentile 0.70423 m over 1,200 samples. |

The [screening table (CSV)](validation/vehicle-lab/cuda-screen.csv) and [JSON records](validation/vehicle-lab/cuda-screen.json) pair each GPU training score with its CPU reference. Differences are GPU minus CPU. To reproduce them, run both onboard commands above with the same bags. Join `fit/report.json` → `gpu_screen` to `fit/freeze.json` → `scores` by profile ID, using `prior_seeded` for `z0.00_b+0.000_v1.0`. Compare the `objective` and `horizons["10"]["relative_depth_m"][0]` fields. The [motion table](validation/ut27-data/follow-up/motion.csv) also shows remaining angular errors. These checks reproduce a prior result on reused recordings. A new vehicle requires its own measurements.

## Yaw and long-duration checks

Start from the frozen CPU heave fit above. Each step writes a new result or subdirectory. The first search freezes its short-window choice, the second measures that choice over 30 s, and the third independently selects from the training scores at both durations. None changes installed settings.

```bash
p=.venv/bin/python
fit=logs/vehicle-lab/cpu-ref/fit
out=logs/vehicle-lab/yaw-review
$p -m tools.yaw_refit "$BAGS" "$fit" "$out" --workers 4
$p -m tools.yaw_refit "$BAGS" "$fit" "$out" --workers 4 --long-check
$p -m tools.yaw_refit "$BAGS" "$fit" "$out" --workers 4 --joint-check
```

The nine-point search varies yaw torque and angular damping. A profile must avoid contacts and keep training depth RMSE within 105% of the reference. The objective combines wrapped yaw and yaw rate. Training uses five recordings. Evaluation reuses four previously studied recordings. Each short replay resets at its window start. Each 30 s replay starts once at the first common measurement.

![Yaw RMSE and mean residual at both durations](validation/vehicle-lab/yaw-horizons.png)

The short search selected a yaw torque factor of 1.25 and unchanged damping. Its absolute 95th percentile yaw residual fell from 2.1905 to 2.0772 rad over 10 s and increased from 1.5071 to 1.7781 rad over 30 s. The joint training objective retained the reference. Reference depth-change RMSE was 0.30075 m and 0.40055 m respectively. See the [metrics and signed residuals](validation/vehicle-lab/yaw-horizons.csv) and the [12 individual short-window traces](validation/vehicle-lab/yaw.svg). No candidate was deployed.

## Limits of the April archive

Two archived eight-motor ROS 2 recordings failed strict import. Maximum PWM gaps were 0.512 and 0.784 s against the 0.25 s limit. The IMU used `fcu_link`, the RC header clock differed from recorder time, and battery values exceeded the measured 10–20 V thrust curve. Keep these logs out of strict fitting until the time base, sensor transforms, supply voltage and sampling are established.

With access to the original archive, run `.venv/bin/python -m tools.replay_archived_surge "$ARCHIVE" logs/april-surge`. The command expects the original model fingerprints, `outputs/notion-crossbag-20260915/fixed_response_report.json` and the corresponding extracted arrays. It loads 20 visual hull meshes and eight motor sites from the saved scene, constrains motion to surge, and replays previous received PWM at a fixed assumed 20 V. The numerical step is 0.5 ms. The existing nominal and fitted parameters and the preselected intervals stay fixed.

On the four two-second cross-recording intervals, endpoint speed RMSE changed from 0.45246 to 0.02898 m/s with the archived fit. The separate fitting interval had 0.02408 m/s absolute error. This checks the archived single-axis result only. The voltage assumption and sparse commands preclude a full six-axis calibration claim.

## Live GPU timing

The standard vehicle completed 60,000 steps in a paced 30 s local ArduSub test with CUDA Graph. There were 224 observed PWM changes, no clock gaps, no sensor sequence discontinuities and a confirmed disarm. Median compute time was 0.343 ms and the 99th percentile was 1.088 ms. Of 60,000 steps, 15,366 exceeded the 0.5 ms compute budget. The mean real-time factor of 1.0 does not guarantee each deadline.

Plain CUDA remained near 0.1 real-time factor during startup on the same host and lost heartbeats. The station now waits for a measured clock and disables new CUDA maneuvers while the clock ratio is below 0.8. The stop path remains available. The custom VECTORED station uses CPU MuJoCo. Its timing is separate from this standard-vehicle GPU test.
