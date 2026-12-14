"""Validation helpers for ArduSub JSON sensor packets."""

from __future__ import annotations

import math


def sitl_json_payload_is_finite(payload: dict[str, object]) -> bool:
    vectors = (payload["imu"]["gyro"], payload["imu"]["accel_body"],
               payload["velocity"], payload["position"], payload["quaternion"], payload["attitude"])
    return math.isfinite(float(payload["timestamp"])) and all(
        math.isfinite(float(x)) for vector in vectors for x in vector
    )


def warn_nonfinite_sitl_json_payload_once(self) -> None:
    if not self._sitl_nonfinite_warned:
        self._sitl_nonfinite_warned = True
        print("[sitl_transport] skip SITL packet: non-finite sensor value", flush=True)


__all__ = ["sitl_json_payload_is_finite", "warn_nonfinite_sitl_json_payload_once"]
