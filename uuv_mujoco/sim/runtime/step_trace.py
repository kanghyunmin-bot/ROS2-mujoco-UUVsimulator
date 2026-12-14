"""Optional raw timing blocks for complete, unpaused headless physics ticks."""

from array import array
from pathlib import Path


class StepTrace:
    """Keep file I/O out of measured run_step calls. Save only complete blocks."""

    def __init__(self, path, timestep):
        self.path = Path(path)
        self.path.touch(exist_ok=False)
        self.dt = timestep
        self.buffer = array("d")

    def record(self, scheduled, started, finished):
        self.buffer.extend((scheduled, started, finished, self.dt))
        if len(self.buffer) == 4096:
            with self.path.open("ab") as output:
                self.buffer.tofile(output)
            del self.buffer[:]
