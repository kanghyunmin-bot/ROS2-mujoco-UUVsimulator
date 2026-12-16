"""Compile a cyclic executive for post-integration SITL releases."""

from dataclasses import dataclass
from graphlib import TopologicalSorter
from math import gcd, isfinite, lcm


@dataclass(frozen=True)
class Task:
    name: str
    hz: int
    after: tuple[str, ...] = ()


def compile_cycle(tasks, tick_hz):
    """Return same-tick work in dependency order. Never read a stale predecessor."""
    tasks = tuple(tasks)
    by_name = {t.name: t for t in tasks}
    if (type(tick_hz) is not int or not 0 < tick_hz <= 100_000
            or not tasks or len(by_name) != len(tasks)):
        raise ValueError("Expected a bounded tick rate and unique tasks")
    for t in tasks:
        if not isinstance(t.name, str) or not t.name or type(t.hz) is not int or not 0 < t.hz <= tick_hz:
            raise ValueError(f"Invalid task {t}")
        if not set(t.after) <= by_name.keys():
            raise ValueError(f"Missing predecessor of {t.name}")
    order = tuple(TopologicalSorter({t.name: t.after for t in tasks}).static_order())
    length = lcm(*(tick_hz // gcd(tick_hz, t.hz) for t in tasks))
    rows = []
    for i in range(length):
        due = {t.name for t in tasks if i * t.hz // tick_hz > (i - 1) * t.hz // tick_hz}
        for name in due:
            if not set(by_name[name].after) <= due:
                raise ValueError(f"Missing same-tick input to {name} at {i}")
        rows.append(tuple(name for name in order if name in due))
    return tuple(rows)


class Calendar:
    """The first completed plant state anchors each simulation epoch."""
    FCU, GENERAL, ACOUSTIC, MODEL, DELIVER = 1, 2, 4, 8, 16

    def __init__(self, mode="static"):
        if mode not in ("shadow", "static", "split", "phased", "balanced"):
            raise ValueError("UUV_SCHEDULE must be legacy, shadow, static, split, phased or balanced")
        self.shadow = mode == "shadow"
        self.balanced = mode == "balanced"
        self.poll_origin = None
        self.split_ping = mode == "split"
        rows = compile_cycle((Task("physics", 2000), Task("fcu", 400, ("physics",)),
                              Task("general", 100, ("fcu",))), 2000)
        self.slots = tuple(int("fcu" in row) | (int("general" in row) << 1) for row in rows)
        if mode in ("phased", "balanced"):
            # Reserve idle ticks between the general capture and the next FCU release.
            self.slots = (self.slots[0], self.ACOUSTIC, self.MODEL, self.DELIVER, *self.slots[4:])
        self.last = None
        self.epoch = self.index = 0

    def slot(self, stamp):
        if not isfinite(stamp):
            raise ValueError("Nonfinite simulation time")
        if self.last is not None:
            if stamp == self.last:
                return 0
            if stamp < self.last:
                self.epoch += 1
                if self.poll_origin is not None:
                    self.poll_origin += self.index * .0005
                self.index = 0
            elif abs(stamp - self.last - .0005) > 1.e-9:
                raise ValueError("Expected a contiguous 2 kHz simulation clock")
        self.last = stamp
        mask = self.slots[self.index]
        self.index = (self.index + 1) % len(self.slots)
        return mask

    def check(self, bit, mask, observed):
        if bool(mask & bit) != observed:
            raise RuntimeError(f"Shadow release mismatch at {self.last} for bit {bit}")


def attach(mode, args, model, bridge, replay, loop_hz):
    """Restrict execution to the validated configuration, before the first step."""
    schedule = Calendar(mode)
    native = getattr(bridge, "native_sensors", None)
    if (not args.sitl or replay or args.engine != "newton-mujoco" or not args.zenoh
            or args.profile != "bluerov2_cad" or model.nu != 6 or model.opt.timestep != .0005
            or args.thruster_loop_hz != 100 or loop_hz != 400 or native is None
            or bridge.sensor_dt != .01 or getattr(native, "_stage_native", False)):
        raise ValueError("Scheduling requires BlueROV2 Standard Newton SITL, Zenoh, "
                         "2000/400/100 Hz and unstaged observers")
    if mode in ("phased", "balanced"):
        if (getattr(args, "device", "cpu") != "cpu" or getattr(bridge, "_enable_ros", False)
                or getattr(bridge, "sensor_input", None) is None):
            raise ValueError("Phased observations require a native CPU sensor snapshot")
        from bridge.observation_phases import ObservationPhases
        bridge._observation_phases = ObservationPhases(bridge, native)
    bridge.schedule = schedule
    native._schedule_ping = schedule.split_ping
    print(f"[schedule] {mode} ticks={len(schedule.slots)}", flush=True)
