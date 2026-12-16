"""Opt-in, single-writer timing journal. Capture work on the plant thread only."""
from contextlib import contextmanager
import os
from struct import Struct
from time import thread_time

HEADER = Struct("<8sd")
MAGIC = b"UUVJOBS1"
FIELDS = ("tick", "mask", "ideal", "ready", "start", "end", "cpu", "sync",
          "mirror", "snapshot", "send", "battery", "geometry", "ping", "motor")
ROW = Struct("<QQ" + "d" * (len(FIELDS) - 2))


class Journal:
    """Persist a bounded block at a time and flush the last short block on exit."""

    FCU, GENERAL, MOTOR, A50, PING = 1, 2, 4, 8, 16

    def __init__(self, path, dt, runtime=None):
        self.driver = getattr(runtime, "mujoco", None)
        self.owners = []
        if runtime is not None and hasattr(runtime, "get_ros_bridge"):
            self.owners = [runtime, self.driver, runtime.get_ros_bridge()]
        self.file = open(path, "xb")
        self.file.write(HEADER.pack(MAGIC, dt))
        self.dt, self.tick = dt, 0
        self.buf = bytearray(ROW.size * 512)
        self.offset = 0

    def __enter__(self):
        for obj in self.owners:
            if obj is not None:
                obj.job_trace = self
        return self

    def __exit__(self, *_):
        for obj in self.owners:
            if obj is not None:
                obj.job_trace = None
        with self.file:
            self.file.write(memoryview(self.buf)[:self.offset])

    def begin(self, ready):
        if not self.tick:
            self.origin = ready
        self.ready = ready
        self.mask = 0
        self.mirror = self.snapshot = self.send = self.battery = 0.
        self.geometry = self.ping = self.motor = 0.
        self.sync = getattr(self.driver, "sync_s", 0.)
        self.cpu = thread_time()

    def end(self, start, end):
        cpu = thread_time() - self.cpu
        sync = getattr(self.driver, "sync_s", 0.) - self.sync
        ROW.pack_into(self.buf, self.offset, self.tick, self.mask,
                      self.origin + self.tick * self.dt, self.ready, start, end,
                      cpu, sync, self.mirror, self.snapshot, self.send, self.battery,
                      self.geometry, self.ping, self.motor)
        self.tick += 1
        self.offset += ROW.size
        if self.offset == len(self.buf):
            self.file.write(self.buf)
            self.offset = 0


@contextmanager
def instrument(run_step, dt):
    path = os.environ.get("UUV_SCHEDULE_TRACE")
    if not path:
        yield None
        return
    if path == "1":
        path = os.environ["UUV_STEP_TRACE"] + ".jobs"
    with Journal(path, dt, getattr(run_step, "__self__", None)) as journal:
        yield journal
