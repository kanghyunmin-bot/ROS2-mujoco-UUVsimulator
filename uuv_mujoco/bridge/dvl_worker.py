"""One A50 beam and velocity job per capture on the CPU static schedule."""
from queue import Empty, SimpleQueue
from threading import Thread
from time import perf_counter, perf_counter_ns

from .ros2_dvl_beam_geometry import cast_beams, dvl_capture_due, prepare_beams
from .ros2_dvl_sensor_runtime import _seconds_to_microseconds, sample_velocity


def validate_dvl_worker(value, mode, device):
    """The static scheduler checks the vehicle and native sensor requirements."""
    if value != "1" or mode != "static" or device != "cpu":
        raise ValueError("UUV_DVL_WORKER must be 0 or 1 and requires static CPU scheduling when enabled")


class DvlWorker:
    """Borrow the frozen acoustic scene only during the same FCU snapshot."""

    def __init__(self):
        self._requests, self._results = SimpleQueue(), SimpleQueue()
        self._pending = None
        self.measured = 0
        self._closed = False
        self.completed = self.waited = self.wait_ns = self.max_wait_ns = 0
        self.thread = Thread(target=self._run, name="uuv-dvl", daemon=True)
        self.thread.start()

    @property
    def pending(self):
        """The producer must not refresh the scene until it has collected the result."""
        return self._pending is not None

    def begin_tick(self, owner, data, velocity_body):
        """Overlap the A50 capture with independent Bar30, IMU and FCU work."""
        if self.pending:
            raise RuntimeError("DVL capture pending at next tick")
        if not dvl_capture_due(owner, data.time):
            return
        journal = getattr(owner, "job_trace", None)
        if journal is not None:
            started = perf_counter()
        scene = owner.sensor_input.geometry(data)
        if journal is not None:
            journal.geometry = perf_counter() - started
        velocity = owner._dvl_body_frd_to_dvl_frd @ (owner._bmj_to_frd @ velocity_body)
        self.submit(owner, scene, velocity)

    def submit(self, owner, scene, velocity=None):
        """Sample surface and mount on the producer, then loan the acoustic scene."""
        if self._closed or self._pending is not None:
            raise RuntimeError("DVL worker closed or capture pending")
        query = prepare_beams(owner, scene)
        timing = owner._dvl_sensor_timing
        stamp = float(scene.time)
        due = timing.next_capture_time_s
        # The scheduler remains the authority. On anchor, rewind or a sparse
        # time jump, reset/retime first and sample serially in the normal path.
        validity = None
        previous = owner._dvl_sensor_last_advance_time_s
        if (velocity is not None and not owner._dvl_sensor_needs_time_anchor
                and (previous is None or stamp >= previous)
                and abs(stamp - due) <= timing.config.schedule.epsilon_s):
            validity = _seconds_to_microseconds(timing.config.clock.timestamp(due), "device capture time")
        self._pending = stamp
        self._requests.put((stamp, query, owner._dvl_sensor_model, velocity, validity))

    def _run(self):
        while (request := self._requests.get()) is not None:
            stamp, query, model, velocity, validity = request
            try:
                beams = cast_beams(query)
                sample = None
                if validity is not None:
                    sample = sample_velocity(model, validity, velocity, None, *beams)
                result = beams, velocity, sample
            except Exception as exc:
                self._results.put((stamp, None, exc))
            else:
                self._results.put((stamp, result, None))

    def collect(self, stamp):
        """Complete the matching capture before reusing its scene or advancing A50."""
        if self._pending is None:
            raise RuntimeError("No DVL capture pending")
        try:
            response = self._results.get_nowait()
        except Empty:
            self.waited += 1
            start = perf_counter_ns()
            try:
                response = self._results.get(timeout=1.)
            except Empty:
                raise RuntimeError("DVL worker timed out") from None
            elapsed = perf_counter_ns() - start
            self.wait_ns += elapsed
            self.max_wait_ns = max(self.max_wait_ns, elapsed)
        captured, result, error = response
        expected, self._pending = self._pending, None
        if error is not None:
            raise RuntimeError("DVL worker failed") from error
        if captured != expected or captured != stamp:
            raise RuntimeError("DVL capture stamp mismatch")
        self.completed += 1
        self.measured += int(result[2] is not None)
        return result

    def close(self):
        """Stop before releasing the scene and report the cost of waiting."""
        if not self._closed:
            self._closed = True
            self._requests.put(None)
        self.thread.join(timeout=2.)
        if self.thread.is_alive():
            raise RuntimeError("DVL worker did not stop")
        print(f"[dvl] completed={self.completed} measured={self.measured} waited={self.waited} "
              f"wait_ns={self.wait_ns} max_wait_ns={self.max_wait_ns}", flush=True)
