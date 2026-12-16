"""Process-owned ArduSub transport for the native, local phased schedule."""

import math
import multiprocessing as mp
import os
import re
import select
import time

from sim.controller import Actuation, Feedback
from .ardusub_exchange import FRAME, LatestCommand, send_frame, store_frame
from .sitl_env import env_flag
from .sitl_transport import SitlTransport


def validate_local(config):
    endpoint = config["sitl_mavlink_endpoint"]
    if (config["sitl_ip"] != "127.0.0.1" or not env_flag("ROS2_UUV_SITL_LOOPBACK_ONLY", False)
            or not re.fullmatch(r"udpin:127\.0\.0\.1:[0-9]+", endpoint)
            or not 0 < int(endpoint.split(":")[-1]) < 65536
            or os.environ.get("ROS2_UUV_SITL_COMMAND_MAVLINK_ENDPOINT", "").strip()
            or env_flag("ROS2_UUV_QGC_MAVLINK_RELAY_ENABLE", False)
            or env_flag("ROS2_UUV_SITL_ALLOW_DIRECT_CMD", False)
            or os.environ.get("UUV_RUN_MODE", "closed_loop").strip().lower() == "plant_replay"
            or not env_flag("ROS2_UUV_SITL_JSON_SERVO_FALLBACK", True)
            or "UUV_LOCAL_PLANT_FD" in os.environ
            or os.environ.get("ROS2_UUV_SITL_SENSOR_REPLAY_PREVIEW_CSV")
            or os.environ.get("ROS2_UUV_SITL_SENSOR_REPLAY_VPD_CSV")):
        raise ValueError("Controller process requires local JSON and udpin MAVLink without replay or relays")


def _serve(pipe, slot, commands, config, poll_hz, sent, done):
    transport = SitlTransport(model=None, **config)
    try:
        if transport.sitl_sock is None or transport._sitl_mav is None or transport.live_wall_external_nav:
            raise RuntimeError("Local SITL endpoints unavailable or wall ExternalNav enabled")
        pending = None

        def capture(values):
            nonlocal pending
            pending = time.monotonic(), values

        transport.set_servo_handler(capture)
        period = 1. / poll_hz
        due = time.monotonic()
        pipe.send_bytes(b"ready")
        while True:
            ready, _, _ = select.select([pipe, transport.sitl_sock], [], [], max(0., due - time.monotonic()))
            if pipe in ready:
                request = pipe.recv_bytes()
                if request == b"stop":
                    break
                if request == b"status":
                    pipe.send(transport.mavlink_telemetry_status())
                elif request == b"send":
                    send_frame(slot, transport)
                    sent.value = transport._sitl_send_counter
                    done.release()
                else:
                    raise RuntimeError("Unexpected controller request")
            now = time.monotonic()
            if now >= due:
                transport.poll_servo()
                due = due + period if now - due < period else now + period
            elif transport.sitl_sock in ready:
                transport._poll_servo_endpoint()
            else:
                continue
            commands.update(transport, pending)
            pending = None
    except (EOFError, BrokenPipeError):
        pass  # Parent has already closed its endpoint.
    finally:
        transport.shutdown()
        pipe.close()


class ArduSubController:
    """One owner for JSON and MAVLink. No shared Python objects or live MuJoCo model."""

    def __init__(self, config, poll_hz):
        validate_local(config)
        if not math.isfinite(poll_hz) or not 5 <= poll_hz <= 200:
            raise ValueError("Controller polling rate must be between 5 and 200 Hz")
        ctx = mp.get_context("spawn")
        self.commands = LatestCommand(ctx)
        self.slot = ctx.RawArray("B", FRAME.size)
        self._completed = ctx.RawValue("Q", 0)
        self._done = ctx.Semaphore(0)
        self._pending = False
        self.pipe, child = ctx.Pipe()
        self.worker = ctx.Process(target=_serve, name="uuv_ardusub", daemon=True,
                                  args=(child, self.slot, self.commands, config, poll_hz,
                                        self._completed, self._done))
        self.sent = 0
        try:
            self.worker.start()
            child.close()
            try:
                ready = self.pipe.poll(10.) and self.pipe.recv_bytes() == b"ready"
            except (EOFError, OSError):
                ready = False
            if not ready:
                raise RuntimeError("Controller failed to start")
        except BaseException:
            child.close()
            self.shutdown()
            raise
        print(f"[controller] ArduSub process pid={self.worker.pid} poll_hz={poll_hz}", flush=True)

    @property
    def vehicle_armed(self):
        return self.commands.armed

    @property
    def vehicle_mode(self):
        return self.commands.mode

    def before_step(self) -> Actuation | None:
        if self._pending:
            raise RuntimeError("Unfinished controller feedback at physics boundary")
        if not self.worker.is_alive():
            raise RuntimeError("Controller process stopped")
        return self.commands.read()

    def publish(self, sample: Feedback):
        if self._pending:
            raise RuntimeError("Cannot overwrite unacknowledged controller feedback")
        store_frame(self.slot, sample)
        self._pending = True
        self.pipe.send_bytes(b"send")

    def finish(self):
        """Join the local send before returning from this same FCU release."""
        if not self._pending:
            return
        if not self._done.acquire(timeout=.5):
            raise TimeoutError("Controller did not acknowledge feedback")
        if self._completed.value != self.sent + 1:
            raise RuntimeError("SITL sensor send count mismatch")
        self.sent += 1
        self._pending = False

    def mavlink_telemetry_status(self):
        self.pipe.send_bytes(b"status")
        if not self.pipe.poll(.5):
            raise TimeoutError("Controller did not acknowledge status")
        return self.pipe.recv()

    def shutdown(self):
        if self.pipe.closed:
            return
        try:
            if self.worker.is_alive():
                self.pipe.send_bytes(b"stop")
        except OSError:
            pass
        finally:
            self.pipe.close()
        if self.worker.pid is not None:
            self.worker.join(1.)
            if self.worker.is_alive():
                self.worker.kill()
                self.worker.join()
            print(f"[controller] acknowledged={self.sent} exit={self.worker.exitcode}", flush=True)
