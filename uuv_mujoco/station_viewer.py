"""Show local station render frames in an isolated passive MuJoCo viewer.

The child owns a separate model and data. Its displayed state never feeds back
into the simulation or the station's sensor and control paths.
"""

import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time

import numpy as np


class NativeViewer:
    """Manage a disposable local viewer without blocking the station loop."""

    def __init__(self, scene_path):
        self.scene_path = Path(scene_path)
        self._socket = None
        self._process = None
        self._status = "closed"
        self._next_send = 0.
        self._last_stamp = None

    def start(self):
        """Start the renderer in a child process, if a display is available."""
        if self._process is not None or self._status == "starting":
            return
        if sys.platform.startswith("linux") and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            self._status = "unavailable"
            return
        try:
            parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        except OSError:
            self._status = "unavailable"
            return
        try:
            parent.setblocking(False)
            self._process = subprocess.Popen(
                [sys.executable, "-m", "uuv_mujoco.station_viewer", str(child.fileno()), str(self.scene_path)],
                pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL,
            )
        except (OSError, ValueError):
            parent.close()
            self._status = "unavailable"
            return
        finally:
            child.close()
        self._last_stamp = None
        self._socket = parent
        self._status = "starting"

    @property
    def status(self):
        """Return the child window state without waiting for it."""
        if self._socket is not None:
            try:
                while True:
                    message = self._socket.recv(16)
                    if message == b"R":
                        self._status = "running"
                    elif message == b"C":
                        self._status = "closed"
                    elif not message:
                        break
            except OSError:
                pass
        if self._process is not None and self._process.poll() is not None:
            self._status = "unavailable" if self._status == "starting" else "closed"
            self._process = None
            self._socket.close()
            self._socket = None
        return self._status

    def update(self, frame):
        """Pace at 30 Hz, dropping repeated poses and frames blocked by congestion."""
        if frame is None or self.status != "running":
            return
        now = time.monotonic()
        if now < self._next_send or frame[0] == self._last_stamp:
            return
        # Allow one early station poll for a fresh 25 Hz pose. Keep a 30 Hz
        # long-run ceiling without banking credits while the window is idle.
        self._next_send = max(self._next_send + 1. / 30., now + .025)
        try:
            self._socket.send(np.asarray(frame, dtype="<f8").tobytes())
            self._last_stamp = frame[0]
        except OSError:
            # A busy or disconnected renderer must never interrupt pilot input.
            pass

    def close(self):
        """Close the child and reap it, including a stalled viewer launch."""
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        if self._process is not None:
            try:
                self._process.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                self._process.terminate()
                try:
                    self._process.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    self._process.kill()
                    self._process.wait()
            self._process = None
        self._status = "closed"


def apply_frame(model, data, frame):
    """Apply a complete private render frame without advancing physics."""
    import mujoco

    if len(frame) != 2 + model.nq + model.nu or not np.isfinite(frame).all():
        return False
    data.time = float(frame[0])
    data.qpos[:] = frame[2:2 + model.nq]
    mujoco.mj_forward(model, data)
    return True


def _run(scene, connection):
    import mujoco
    import mujoco.viewer

    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    base = model.body("base_link").id
    with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as viewer:
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = base
            viewer.cam.distance = 1.45
            viewer.cam.azimuth = 135.
            viewer.cam.elevation = -18.
        connection.send(b"R")
        connection.setblocking(False)
        while viewer.is_running():
            # A normal 25 Hz producer wakes select. Poll less often only when idle.
            ready, _, _ = select.select([connection], [], [], .08)
            latest = None
            if ready:
                for _ in range(256):
                    try:
                        packet = connection.recv(65536)
                    except BlockingIOError:
                        break
                    if not packet:
                        return
                    latest = packet
            if latest is not None and len(latest) % 8 == 0:
                with viewer.lock():
                    apply_frame(model, data, np.frombuffer(latest, dtype="<f8"))
            viewer.sync()
        try:
            connection.send(b"C")
        except (BrokenPipeError, ConnectionResetError):
            pass


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as client:
        _run(Path(sys.argv[2]), client)
