"""Local shared memory. Only the controller process interprets ArduSub messages."""

import struct

import numpy as np

from sim.controller import Actuation, Feedback
from sim.transport import neutral_pwm_frame
from .sitl_types import VerticalEstimate

# One frame in flight. The request transfers ownership until the send is acknowledged.
FRAME = struct.Struct("<25d4?")
_COMMAND = struct.Struct("<Qd?32sB32H")


def store_frame(slot, sample: Feedback):
    p, b, r, ext = sample.pressure, sample.barometer, sample.rangefinder, sample.external_position
    FRAME.pack_into(slot, 0, sample.stamp, *sample.gyro, *sample.acceleration,
                    *sample.quaternion, *sample.position, *sample.velocity,
                    sample.depth, sample.altitude, p if p is not None else 0.,
                    b if b is not None else 0., r if r is not None else 0.,
                    *(ext if ext is not None else (0., 0., 0.)),
                    p is not None, b is not None, r is not None, ext is not None)


def send_frame(slot, transport):
    v = np.frombuffer(slot, dtype="<f8", count=25)
    pressure, barometer, distance, external = struct.unpack_from("4?", slot, 25 * 8)
    vertical = VerticalEstimate(float(v[17]), float(v[19]) if pressure else None,
                                v[11:14], v[14:17], float(v[18]), v[22:25] if external else None)
    transport.send_state(float(v[0]), v[1:4], v[4:7], vertical, v[7:11],
                         rangefinder_distance_m=float(v[21]) if distance else None,
                         pressure_pa=float(v[20]) if barometer else None)


class LatestCommand:
    """Match the JSON receiver's latest-value policy, without refreshing old PWM."""

    def __init__(self, ctx):
        self.lock = ctx.Lock()
        self.slot = ctx.RawArray("B", _COMMAND.size)
        # Private counters in each process. Only the slot and its lock are shared.
        self.sequence = 0
        self.armed, self.mode = False, ""
        self._last = (0., [])

    def update(self, transport, command):
        armed, mode = transport.vehicle_armed, transport.vehicle_mode
        if command is None and (armed, mode) == (self.armed, self.mode):
            return
        if command is not None:
            self.sequence += 1
            self._last = command
        elif self.armed and not armed:
            # A newly disarmed vehicle cannot release an unread active command.
            stamp, values = self._last
            self._last = stamp, neutral_pwm_frame(len(values))
        received, pwm = self._last
        self.armed, self.mode = armed, mode
        with self.lock:
            _COMMAND.pack_into(self.slot, 0, self.sequence, received, armed, mode.encode(),
                               len(pwm), *pwm, *([0] * (32 - len(pwm))))

    def read(self):
        if not self.lock.acquire(timeout=.05):
            raise RuntimeError("Controller command slot unavailable")
        try:
            seq, received, armed, mode, size, *values = _COMMAND.unpack_from(self.slot)
        finally:
            self.lock.release()
        self.armed, self.mode = armed, mode.rstrip(b"\0").decode()
        if seq != self.sequence:
            self.sequence = seq
            return Actuation(values[:size], received)
        return None
