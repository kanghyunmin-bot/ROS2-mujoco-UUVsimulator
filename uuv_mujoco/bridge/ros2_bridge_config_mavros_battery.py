"""Initialize battery status before the first shared telemetry snapshot."""

from __future__ import annotations


def configure_mavros_battery_defaults(bridge: object) -> None:
    bridge.battery_state = None


__all__ = ["configure_mavros_battery_defaults"]
