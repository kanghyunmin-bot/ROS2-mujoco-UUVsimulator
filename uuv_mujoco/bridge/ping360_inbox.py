"""Apply Ping360 settings on the simulation thread, never on a network thread."""

from dataclasses import replace
import json
import math
from collections import deque

from .ping360_sim import Ping360Simulator


def install_config(owner, config):
    """Build a replacement before swapping the simulated device."""
    sonar = Ping360Simulator(owner.model, config) if config.enabled else None
    if sonar is not None and not sonar.active:
        raise ValueError("missing sonar site")
    owner._ping360_config = config
    owner._ping360 = sonar
    if sonar is not None:
        owner._ping360_site_id = sonar.site_id
    renderer = getattr(owner, "_ping360_image_renderer", None)
    if renderer is not None:
        renderer.reset()


class PingConfigInbox:
    """Queue a bounded number of local requests and acknowledge applied settings.

    A publisher session has a single increasing configuration sequence.
    At most one request is processed per sensor tick. Under overload the oldest
    pending request is dropped. A sender must wait for its acknowledgement.
    """

    def __init__(self):
        self._pending = deque(maxlen=8)
        self._last = -1

    def receive(self, sample):
        """Retain only small payloads without changing the physical state."""
        payload = sample.payload
        self._pending.append(payload.to_bytes() if len(payload) <= 512 else b"")

    def apply_next(self, owner):
        """Apply a valid partial update atomically or return a rejection reason."""
        try:
            raw = self._pending.popleft()
        except IndexError:
            return None
        seq = None
        try:
            packet = json.loads(raw)
            if not isinstance(packet, dict):
                raise ValueError
            number = packet.get("seq")
            if type(number) is not int or not 0 <= number < 2**63:
                raise ValueError
            seq = number
            if seq <= self._last:
                return dict(request_seq=seq, ok=False, reason="stale")
            if owner._ping360 is None:
                return dict(request_seq=seq, ok=False, reason="disabled")
            changes = {k: v for k, v in packet.items() if k != "seq"}
            config = owner._ping360_config
            bounds = {
                "requested_range_m": (config.min_range_m, config.max_range_m),
                "gain_setting": (0, 2),
                "num_steps": (config.min_num_steps, config.max_num_steps),
            }
            if not changes or not changes.keys() <= bounds.keys():
                raise ValueError
            for name, value in changes.items():
                types = (float, int) if name == "requested_range_m" else (int,)
                low, high = bounds[name]
                if type(value) not in types or not math.isfinite(value) or not low <= value <= high:
                    raise ValueError
            install_config(owner, replace(config, **changes))
        except (ValueError, TypeError, OverflowError):
            return dict(request_seq=seq, ok=False, reason="invalid")
        self._last = seq
        settings = owner._ping360.settings
        return dict(request_seq=seq, ok=True, effective_range_m=settings.effective_range_m,
                    gain_setting=int(settings.gain_setting), num_steps=int(settings.num_steps))
