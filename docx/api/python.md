# Python API

## ArduSub SITL and MAVSDK

Install the dependencies with `make sitl-setup`. From the project root, import the session manager with `from uuv_mujoco.sitl import simulation`.

::: sitl

::: mavsdk_client

## Viser and motion tests

The [BlueROV2 station](../communication.md#viser) starts a passive native viewer by default. The web station handles commands and telemetry. Viser is optional.

::: pilot

::: viser_app

::: station_viewer

::: viser_scene

::: bridge.plant_link

## Newton and Zenoh

::: physics.engines

::: physics.legacy.semi_implicit

The previous import `physics.newton_step.NewtonStep` remains available for compatibility.

::: physics.newton_mujoco_step

::: bridge.zenoh_sensors

::: zenoh_vehicle

## Sensor runtime and shared clock

::: bridge.sensor_runtime

::: bridge.rigid_sensors

::: bridge.free_joint_input

::: bridge.simulation_clock

::: bridge.ping360_inbox

## Power consumption

::: bridge.battery

## T200 thrusters

The real-time and offline paths handle voltage differently. When comparing logs, record the path and the effective voltage used for each run.

### Real-time voltage interpolation

::: sim.physics.thruster_performance_loader

### Transient response to normalized commands

::: sim.physics.thruster_dynamics

::: physics.t200

::: physics.hull

::: physics.displacement

### Offline curve at a single voltage

::: physics.thruster_performance

## Inertial measurement unit

::: bridge.imu_sensor_model

## Bar30 pressure sensor

::: bridge.bar30_sensor_model

## A50 Doppler velocity log

::: bridge.dvl_a50_sensor_model
