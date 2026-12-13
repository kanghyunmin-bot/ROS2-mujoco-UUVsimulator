"""Compute one physical snapshot before optional transport-specific formatting."""

from .battery import update_battery
from .ros2_publish_state import prepare_ros_publish_state
from .simulation_clock import SimulationClock


def publish_snapshot(owner, data, sim_t, snapshot, *, general_due=True):
    """Share a simulation clock and electrical estimate across consumers."""
    clock = getattr(owner, "simulation_clock", None)
    if clock is None:
        clock = owner.simulation_clock = SimulationClock()
    clock.update(sim_t)
    if general_due:
        update_battery(owner, data, sim_t)

    # Advance device emulation and sensor delivery even without a ROS peer.
    state = prepare_ros_publish_state(owner, data, snapshot)
    native = getattr(owner, "native_sensors", None)
    if native is not None:
        native.publish(owner, state, data, general_due)
    if owner._enable_ros:
        from .ros2_bridge_publish_ros import publish_ros_state
        publish_ros_state(owner, data, state, clock, general_due=general_due)
