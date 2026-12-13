"""Map a propulsion energy estimate to sensor_msgs/BatteryState."""

from __future__ import annotations

from typing import Any
import math


def build_battery_msg(battery_state_type: type, stamp: Any, *, estimate: dict | None) -> Any:
    """Represent missing telemetry with NaN and discharge with negative current."""
    msg = battery_state_type()
    msg.header.stamp = stamp
    msg.header.frame_id = "base_link"
    state = estimate if estimate and estimate.get("valid") else {}
    msg.present = bool(state)
    msg.voltage = state.get("voltage_v", math.nan)
    msg.current = -state.get("current_a", math.nan)
    soc, capacity = state.get("soc_fraction"), state.get("capacity_ah")
    msg.percentage = math.nan if soc is None else soc
    msg.capacity = math.nan if capacity is None else capacity
    msg.charge = msg.capacity * msg.percentage
    msg.design_capacity = msg.temperature = math.nan
    msg.location = "simulated_esc_bus"
    return msg


__all__ = ["build_battery_msg"]
