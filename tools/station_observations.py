"""Bounded, read-only observation of native sensor delivery on a local station."""
from collections import defaultdict
import math

from tools.check_zenoh import SENSORS


class Delivery:
    """Track sequence continuity and simulated delay without retaining sonar images."""

    def __init__(self):
        self.counts = defaultdict(int)
        self.bad = defaultdict(int)
        self.previous = {}
        self.delays = defaultdict(list)

    def record(self, name, packet):
        if name not in SENSORS:
            return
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
            rows[k] = dict(packets=self.counts[k], discontinuities=self.bad[k],
                           modeled_median_ms=median(delays) if delays else None,
                           modeled_max_ms=max(delays) if delays else None)
        return rows
