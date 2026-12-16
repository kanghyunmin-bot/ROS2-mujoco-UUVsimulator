"""Compute one physical snapshot before optional transport-specific formatting."""

import time
from typing import NamedTuple

import numpy as np

from .battery import update_battery
from .dvl_a50_sensor_model import A50SensorSample
from .ros2_dvl_beam_geometry import dvl_capture_due, dvl_beam_geometry_from_mujoco
from .ros2_dvl_sensor_runtime import advance_dvl_sensor_runtime
from .simulation_clock import SimulationClock


class _A50Input(NamedTuple):
    sim_t: float
    gyro_bmj: np.ndarray | None
    dvl_vel_dvl_frd: np.ndarray | None
    dvl_beam_ranges_m: tuple | None
    dvl_beam_incidence_cosines: tuple | None
    dvl_altitude_m: None = None
    prepared_velocity: A50SensorSample | None = None


def _advance_a50(owner, geometry, sim_t, snapshot, due, worker=None, *, beams=None):
    """Advance the device clocks at FCU cadence without building ROS messages."""
    velocity = ranges = incidence = sample = None
    if due:
        if worker is None:
            velocity = owner._dvl_body_frd_to_dvl_frd @ (owner._bmj_to_frd @ snapshot.dvl_vel_body_bmj)
            ranges, incidence = beams if beams is not None else dvl_beam_geometry_from_mujoco(owner, geometry)
        else:
            (ranges, incidence), velocity, sample = worker.collect(sim_t)
    # Pending deliveries must drain even on ticks with no new beams.
    state = _A50Input(sim_t, snapshot.gyro_bmj, velocity, ranges, incidence, prepared_velocity=sample)
    advance_dvl_sensor_runtime(owner, state)


def publish_snapshot(owner, data, sim_t, snapshot, *, general_due=True):
    """Share a simulation clock and electrical estimate across consumers."""
    clock = getattr(owner, "simulation_clock", None)
    if clock is None:
        clock = owner.simulation_clock = SimulationClock()
    clock.update(sim_t)
    journal = getattr(owner, "job_trace", None)
    if general_due:
        if journal is not None:
            started = time.perf_counter()
        update_battery(owner, data, sim_t)
        if journal is not None:
            journal.battery = time.perf_counter() - started

    native = getattr(owner, "native_sensors", None)
    source = getattr(owner, "sensor_input", None)
    if source is not None and not owner._enable_ros:
        # The TCP device needs modeled A50 reports, not a complete ROS publish
        # state. Keep command processing and both wire streams immediate.
        device = owner._dvl_device_emulator_enabled
        due = dvl_capture_due(owner, sim_t)
        if journal is not None:
            if due:
                journal.mask |= journal.A50
            started = time.perf_counter()
        worker = getattr(owner, "_dvl_worker", None)
        if worker is not None and worker.pending:
            geometry = source.scene
            if not due or geometry.time != sim_t:
                raise RuntimeError("DVL capture changed during FCU processing")
        else:
            if worker is not None and due:
                raise RuntimeError("Missing scheduled DVL query")
            geometry = None
            if due or (general_due and owner._ping360 is not None):
                if general_due and getattr(getattr(owner, "schedule", None), "balanced", False):
                    geometry = source._freeze_pose(data)
                else:
                    geometry = source.geometry(data)
            if journal is not None and geometry is not None:
                journal.geometry = time.perf_counter() - started
        if not device and getattr(native, "_stage_native", False) and owner.enable_sitl:
            native._stage_snapshot(owner, snapshot, geometry, sim_t, general_due, due)
            return
        if device:
            from .ros2_dvl_device_emulator_runtime import synchronize_dvl_device_commands
            from .ros2_publish_state import _forward_dvl_device_deliveries

            synchronize_dvl_device_commands(owner, sim_t=sim_t, rot_world_body=snapshot.base_rot_enu)
        phases = getattr(owner, "_observation_phases", None)
        if general_due and phases is not None:
            phases.capture(snapshot, geometry, sim_t, due)
            return
        _advance_a50(owner, geometry, sim_t, snapshot, due, worker)
        if device:
            _forward_dvl_device_deliveries(owner)
        if geometry is None:
            geometry = data
        state = snapshot
    else:
        from .ros2_publish_state import prepare_ros_publish_state
        geometry = data if source is None else source.geometry(data)
        state = prepare_ros_publish_state(owner, geometry, snapshot)
    if native is not None:
        native.publish(owner, state, geometry, general_due)
    if owner._enable_ros:
        from .ros2_bridge_publish_ros import publish_ros_state
        publish_ros_state(owner, data, state, clock, general_due=general_due)
