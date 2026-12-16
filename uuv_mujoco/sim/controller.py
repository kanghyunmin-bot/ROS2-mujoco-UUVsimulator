"""Controller boundary. The plant owns the simulation clock and all model state."""

from typing import NamedTuple, Protocol, Sequence


class Feedback(NamedTuple):
    """One post-integration sample in SI units, FRD body and NED world frames."""
    stamp: float
    gyro: Sequence[float]
    acceleration: Sequence[float]
    quaternion: Sequence[float]
    position: Sequence[float]
    velocity: Sequence[float]
    depth: float
    altitude: float
    pressure: float | None
    barometer: float | None
    rangefinder: float | None
    external_position: Sequence[float] | None


class Actuation(NamedTuple):
    pwm: list[int]
    received_at: float  # Original monotonic time, including any IPC delay in the age.


class Controller(Protocol):
    """Read the newest command before integration and publish at FCU releases."""

    def before_step(self) -> Actuation | None: ...
    def publish(self, sample: Feedback) -> None: ...
    def finish(self) -> None: ...
    def shutdown(self) -> None: ...
