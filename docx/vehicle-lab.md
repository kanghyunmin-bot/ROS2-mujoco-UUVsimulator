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

![Synthetic model preview, recorded topics and saved comparison](validation/vehicle-lab/vehicle-result.png)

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

Check `comparison/depth.svg`, `comparison/motion.csv` and `comparison/depth-residuals.csv`. The CUDA run also records `fit/report.json` with screening ranks, CPU confirmation and aggregate vehicle steps per second. That rate covers synchronized CUDA graph execution and excludes preparation, CPU confirmation and evaluation. Custom vehicles use CPU. This tool does not qualify real-time control or change any live mixer.

## Recorded workflow check

On 2026-12-15 the implementation at `c16a965` reproduced the registered DFKI result on a Ryzen 9 9950X3D and an RTX 5080. The comparison used MuJoCo 4.1.0, Newton 1.9.0, MJWarp 4.1.0 and Warp 1.20.1. Both searches selected `z0.25_b-0.005_v1.1`. The CPU and CUDA workflows exported byte-identical motion and depth tables and the same [depth RMSE and residual plot](validation/ut27-data/follow-up/depth.svg) after CPU verification.

| Check | Observation |
| --- | --- |
| Screen throughput, one pass | 4,050,000 vehicle steps in 39.189 s, or 103,346 per second. Timing began after CUDA graph capture and synchronization. No initial replay samples were discarded. |
| Largest absolute difference across 27 training candidates | 0.000468 in the normalized objective and 0.000572 m in pooled 10 s depth-change RMSE. These comparisons include different sensor models. |
| Paired 10 s regression depth-change RMSE | Standard 0.55832 m, selected 0.30075 m. The selected profile uses an initial vertical velocity estimate from preceding pressure. |
| Selected 10 s signed depth residual | Mean −0.04328 m, absolute 95th percentile 0.70423 m over 1,200 samples. |

The [screening table (CSV)](validation/vehicle-lab/cuda-screen.csv) and [JSON records](validation/vehicle-lab/cuda-screen.json) pair each GPU training score with its CPU reference. Differences are GPU minus CPU. To reproduce them, run both onboard commands above with the same bags. Join `fit/report.json` → `gpu_screen` to `fit/freeze.json` → `scores` by profile ID, using `prior_seeded` for `z0.00_b+0.000_v1.0`. Compare the `objective` and `horizons["10"]["relative_depth_m"][0]` fields. The [motion table](validation/ut27-data/follow-up/motion.csv) also shows remaining angular errors. These checks reproduce a prior result on reused recordings. A new vehicle requires its own measurements.
