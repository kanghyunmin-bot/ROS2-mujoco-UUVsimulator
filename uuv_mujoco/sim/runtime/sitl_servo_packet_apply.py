"""Packet application helpers for SITL/plant-replay PWM servo runtime."""

from __future__ import annotations

import time

from .sitl_servo_pwm import copy_servo_pwm_values, packet_commands_from_pwm


def apply_servo_packet(runtime: object, pwm_values: list[int], *, received_at: float | None = None) -> None:
    copy_servo_pwm_values(runtime.pwm_values, pwm_values)
    packet_commands = packet_commands_from_pwm(
        all_thruster_names=runtime.all_thruster_names,
        raw_map=runtime.raw_map,
        servo_signs=runtime.servo_signs,
        pwm_values=pwm_values,
    )
    # The mapper initializes every motor to neutral and saturates every mapping.
    runtime.cmd_norm.update(packet_commands)
    runtime.last_wall["value"] = time.monotonic() if received_at is None else received_at


__all__ = ["apply_servo_packet"]
