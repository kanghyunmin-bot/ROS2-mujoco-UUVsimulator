"""Bounded, read-only observation of native sensor delivery on a local station."""
from collections import defaultdict
import math
import struct

from tools.check_zenoh import SENSORS


class Delivery:
    """Track sequence continuity and simulated delay without retaining sonar images."""

    def __init__(self):
        self.counts = defaultdict(int)
        self.bad = defaultdict(int)
        self.previous = {}
        self.delays = defaultdict(list)
        self.transport = defaultdict(list)

    def record(self, name, packet, *, attachment=None, received_s=None):
        if name not in SENSORS:
            return
        if attachment is not None:
            raw = attachment.to_bytes()
            if len(raw) != 8 or received_s is None:
                raise ValueError("Invalid Zenoh send timestamp")
            delay = received_s - struct.unpack("!Q", raw)[0] * 1e-9
            if not math.isfinite(delay) or delay < 0:
                raise ValueError("Invalid local Zenoh transport delay")
            self.transport[name].append(1000 * delay)
        seq, stamp = packet["seq"], packet["capture_s"]
        if not isinstance(seq, int) or not math.isfinite(stamp):
            raise ValueError("Invalid sensor sequence or capture time")
        if name in self.previous:
            last, t = self.previous[name]
            if seq != last + 1 or stamp <= t:
                self.bad[name] += 1
        self.previous[name] = seq, stamp
        self.counts[name] += 1
        if "arrival_s" in packet:
            delay = packet["arrival_s"] - stamp
            if not math.isfinite(delay) or delay < 0:
                raise ValueError("Sensor delivery precedes capture or is not finite")
            self.delays[name].append(1000 * delay)

    def report(self):
        from statistics import median
        rows = {}
        for k in SENSORS:
            delays = self.delays[k]
            times = sorted(self.transport[k])
            rows[k] = dict(transport_samples=len(times),
                           transport_median_ms=median(times) if times else None,
                           transport_p99_ms=times[math.ceil(.99*len(times))-1] if times else None,
                           packets=self.counts[k], discontinuities=self.bad[k],
                           modeled_median_ms=median(delays) if delays else None,
                           modeled_max_ms=max(delays) if delays else None)
        return rows
