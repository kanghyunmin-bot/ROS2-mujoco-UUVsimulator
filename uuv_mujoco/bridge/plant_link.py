"""Private, non-blocking datagrams between one local SITL supervisor and its plant.

The MAVSDK owner forwards validated ArduSub heartbeats. Only the local renderer
can request visual joint transforms. Neither direction uses a public topic.
"""
import math
import socket
import struct
import time

import numpy as np

HEARTBEAT = struct.Struct("<dBI")
MAX_AGE = 2.5


def forward_heartbeat(sock, packet, received):
    """Forward FCU state only, never infer authority from a requested command."""
    if packet.get("type") != 12 or packet.get("autopilot") != 3:
        return
    try:
        sock.send(HEARTBEAT.pack(received, packet["base_mode"], packet["custom_mode"]))
    except (OSError, KeyError, struct.error):
        # A missing packet cannot refresh the receiver's authorization.
        return


class PlantLink:
    """Consume FCU heartbeats and optionally provide render frames to the parent."""

    def __init__(self, sock, render=False):
        self.sock = sock
        self.sock.setblocking(False)
        self.render = render
        self.last = -math.inf
        self.frame_t = -math.inf
        self.armed = False
        self.mode = None

    def poll(self, transport, now=None):
        """Fail closed during startup, after a disconnect or on stale state."""
        now = time.monotonic() if now is None else now
        while True:
            try:
                packet = self.sock.recv(64)
            except BlockingIOError:
                break
            except OSError:
                self.armed = False
                break
            if len(packet) != HEARTBEAT.size:
                self.armed = False
                break
            stamp, flags, mode = HEARTBEAT.unpack(packet)
            if not (self.last < stamp <= now and now - stamp <= MAX_AGE):
                continue
            self.last, self.armed, self.mode = stamp, bool(flags & 128), mode
        ready = 0 <= now - self.last <= MAX_AGE
        transport._sitl_vehicle_armed = ready and self.armed
        transport._sitl_vehicle_mode = ("MANUAL" if self.mode == 19 else str(self.mode)) if ready else ""

    def draw(self, data):
        """Sample the physics configuration at 25 Hz for display only."""
        if not self.render or 0 <= data.time - self.frame_t < .04 - 1e-8:
            return
        self.frame_t = data.time
        frame = np.concatenate(([data.time, data.ncon], data.qpos, data.ctrl))
        try:
            self.sock.send(frame.astype("<f8", copy=False).tobytes())
        except OSError:
            pass  # Rendering must never block or stop a physics step.

    def close(self):
        """Release the inherited socket."""
        self.sock.close()
