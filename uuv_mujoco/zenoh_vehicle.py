"""Local Zenoh adapter for managed ArduSub SITL telemetry and optional manual input.

The FCU is the sole source of vehicle state. This client never opens an inbound
port. Manual commands require an explicit opt-in and the same host clock.
"""
from contextlib import contextmanager, ExitStack
import json
import math
import threading
import time

VEHICLE = "uuv/bluerov2/vehicle"
MANUAL = "uuv/bluerov2/cmd/manual"
TTL = 0.25
NEUTRAL = (0., 0., .5, 0.)


class _Vehicle:
    """Keep one newest input. All MAVSDK access happens outside Zenoh callbacks."""

    def __init__(self, sub, enabled):
        self.sub = sub
        self.enabled = enabled
        self.lock = threading.Lock()
        self.pending = None
        self.last_seq = -1
        self.rejected = 0
        self.until = None
        self.seq = 0

    def receive(self, sample):
        """Admit only fresh, ordered inputs with the exact manual schema."""
        try:
            raw = sample.payload.to_bytes()
            if not self.enabled or len(raw) > 512:
                raise ValueError
            p = json.loads(raw)
            if not isinstance(p, dict) or p.keys() - {"roll"} != {"seq", "monotonic_s", "x", "y", "z", "r"}:
                raise ValueError
            seq, stamp = p["seq"], p["monotonic_s"]
            axes = tuple(p[key] for key in ("x", "y", "z", "r"))
            if "roll" in p:
                axes += (p["roll"],)
            if type(seq) is not int or not 0 <= seq < 2**63:
                raise ValueError
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in (stamp, *axes)):
                raise ValueError
            if not all(-1 <= v <= 1 for v in axes) or axes[2] < 0:
                raise ValueError
            with self.lock:
                if seq <= self.last_seq or not 0 <= time.monotonic() - stamp < TTL:
                    raise ValueError
                self.pending = (stamp + TTL, axes)
                self.last_seq = seq
        except (TypeError, ValueError, OverflowError):
            with self.lock:
                self.rejected += 1

    def neutral(self):
        """Release only an input we previously sent. Do not override another client."""
        if self.until is not None:
            self.sub.manual(*NEUTRAL)
            self.until = None

    def tick(self):
        """Forward one fresh sample, then return to neutral on expiry or link loss."""
        try:
            heartbeat = self.sub.read("HEARTBEAT", timeout=0) if self.sub.system.is_connected() else None
        except TimeoutError:
            heartbeat = None
        with self.lock:
            pending, self.pending = self.pending, None
            if pending and (not heartbeat or pending[0] <= time.monotonic()):
                self.rejected += 1
                pending = None
        if pending:
            until, axes = pending
            if len(axes) == 5:
                self.sub.manual_with_roll(*axes)
            else:
                self.sub.manual(*axes)
            self.until = until
        elif not heartbeat or (self.until is not None and time.monotonic() >= self.until):
            self.neutral()
        return heartbeat

    def status(self, heartbeat):
        """Report link health and FCU mode. Missing heartbeat makes state unknown."""
        with self.lock:
            row = dict(seq=self.seq, monotonic_s=time.monotonic(),
                       connected=bool(heartbeat), system_id=self.sub.system.get_system_id(),
                       armed=bool(heartbeat["base_mode"] & 128) if heartbeat else None,
                       custom_mode=heartbeat["custom_mode"] if heartbeat else None,
                       manual_enabled=self.enabled, manual_active=self.until is not None,
                       last_manual_seq=self.last_seq if self.last_seq >= 0 else None,
                       rejected=self.rejected)
            self.seq += 1
        return json.dumps(row, allow_nan=False).encode()


@contextmanager
def vehicle_link(sub, port, *, manual=False):
    """Publish FCU status at 5 Hz. An optional manual watchdog ticks at 20 Hz."""
    import zenoh
    from mavsdk.plugins.manual_control import ManualControlError

    config = zenoh.Config()
    config.insert_json5("mode", '"client"')
    config.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{port}"]))
    config.insert_json5("scouting/multicast/enabled", "false")
    vehicle = _Vehicle(sub, manual)
    stop = threading.Event()
    with ExitStack() as stack:
        session = stack.enter_context(zenoh.open(config))
        pub = stack.enter_context(session.declare_publisher(VEHICLE))
        if manual:
            stack.enter_context(session.declare_subscriber(MANUAL, vehicle.receive))

        def worker():
            next_report = 0.
            try:
                while not stop.is_set():
                    try:
                        heartbeat = vehicle.tick()
                    except (TimeoutError, ManualControlError):
                        heartbeat = None
                    now = time.monotonic()
                    if now >= next_report:
                        pub.put(vehicle.status(heartbeat))
                        next_report = now + .2
                    stop.wait(.05)
            finally:
                try:
                    vehicle.neutral()
                except (TimeoutError, ManualControlError):
                    print("[zenoh] unable to confirm neutral input on link loss", flush=True)

        thread = threading.Thread(target=worker, name="sitl-vehicle", daemon=True)
        thread.start()
        try:
            yield
        finally:
            stop.set()
            thread.join()
