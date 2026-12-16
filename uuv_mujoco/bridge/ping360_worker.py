"""Optional single-consumer Ping360 pipeline for CPU SITL."""
from copy import copy
from queue import Empty, SimpleQueue
from threading import Thread

import mujoco as mj
import numpy as np

from .ping360_sim import Ping360Simulator


def worker_requested(value, mode, device):
    """The static calendar validates the remaining plant and transport constraints."""
    if value == "0":
        return False
    if value != "1" or mode != "static" or device != "cpu":
        raise ValueError("UUV_PING_WORKER must be 0 or 1 and requires static CPU scheduling when enabled")
    return True


class _Capture:
    def __init__(self, model):
        self.qpos = np.empty(model.nq)
        self.pos = np.empty((model.nmocap, 3))
        self.quat = np.empty((model.nmocap, 4))


class PingWorker:
    """A single producer loans two reusable captures to a FIFO consumer."""

    def __init__(self, model, publish):
        self._model = copy(model)
        self._scene = mj.MjData(self._model)
        self._publish = publish
        self._free, self._jobs = SimpleQueue(), SimpleQueue()
        for _ in range(2):
            self._free.put(_Capture(model))
        self._version = self.submitted = self.completed = 0
        self._epoch = self._source = self._failure = None
        self._closed = False
        self.thread = Thread(target=self._run, name="uuv-ping360", daemon=True)
        self.thread.start()

    def check(self):
        """Propagate a consumer failure on the producer thread."""
        if self._failure is not None:
            raise RuntimeError("Ping360 worker failed") from self._failure

    def boundary(self, epoch, config):
        """Never let an older publish cross a new clock epoch or settings ACK."""
        self.check()
        if self._closed:
            raise RuntimeError("Ping360 worker is closed")
        # The inbox replaces the settings object on every accepted command,
        # including a command that repeats the current values.
        if self._epoch == epoch and self._source is config:
            return
        if self.completed != self.submitted:
            raise RuntimeError("Ping360 capture pending at epoch or settings change")
        self._epoch, self._source = epoch, config
        self._version += 1
        self._config = copy(config)

    def submit(self, data, wet):
        """Copy the current pose into a free slot without waiting for capacity."""
        self.check()
        if self._closed or not self._version:
            raise RuntimeError("Ping360 worker is not accepting captures")
        try:
            job = self._free.get_nowait()
        except Empty:
            raise RuntimeError("Ping360 worker full") from None
        job.seq, job.epoch, job.version = self.submitted, self._epoch, self._version
        job.config, job.stamp, job.wet = self._config, float(data.time), wet
        job.qpos[:] = data.qpos
        job.pos[:] = data.mocap_pos
        job.quat[:] = data.mocap_quat
        self.submitted += 1
        self._jobs.put(job)

    def _run(self):
        previous = None
        scene = self._scene
        try:
            while (job := self._jobs.get()) is not None:
                if job.seq != self.completed:
                    raise RuntimeError("Ping360 capture out of order")
                if previous != (job.epoch, job.version):
                    sonar = Ping360Simulator(self._model, job.config)
                    previous = job.epoch, job.version
                if job.wet:
                    scene.time = job.stamp
                    scene.qpos[:] = job.qpos
                    scene.mocap_pos[:] = job.pos
                    scene.mocap_quat[:] = job.quat
                    mj.mj_fwdPosition(self._model, scene)
                    sample = sonar.update(scene, job.stamp)
                    if sample is not None and sample.updated:
                        self._publish(sample)
                else:
                    sonar._latest = None
                    sonar._next_profile_t = -1.
                self.completed += 1
                self._free.put(job)
        except BaseException as exc:
            self._failure = exc

    def close(self):
        """Drain queued captures and bound the shutdown wait."""
        if not self._closed:
            self._closed = True
            self._jobs.put(None)
        self.thread.join(timeout=5.)
        if self.thread.is_alive():
            raise RuntimeError("Ping360 worker did not stop")
        self.check()
