"""Read-only loopback viewer for the BlueROV2 window and native Zenoh sensors."""
from collections import deque
import argparse
import base64
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import re
import subprocess
import threading
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
KEY = "uuv/bluerov2/"
TITLE = "MuJoCo : bluerov2_research_pool_10x5x5"
STREAMS = ("imu", "bar30", "dvl", "ping360")
LOOPBACK = "127.0.0.1"


class Monitor:
    """Keep a bounded sensor history. Sequence gaps are counted since connection."""

    def __init__(self):
        self.lock = threading.Lock()
        self.data = {}
        self.times = {k: deque(maxlen=600) for k in STREAMS}
        self.gaps = dict.fromkeys(STREAMS, 0)
        self.sweep = np.zeros((400, 144), np.uint8)
        self.seen = np.zeros(400)
        self.malformed = 0

    def receive(self, sample):
        kind = str(sample.key_expr).removeprefix(KEY)
        if kind not in STREAMS:
            return
        try:
            self.ingest(kind, json.loads(sample.payload.to_bytes()), time.monotonic())
        except (ValueError, TypeError, KeyError, IndexError, OverflowError):
            with self.lock:
                self.malformed += 1

    def ingest(self, kind, packet, now):
        if not isinstance(packet, dict) or not isinstance(packet["seq"], int):
            raise ValueError("Invalid packet")
        if not math.isfinite(packet["capture_s"]):
            raise ValueError("Invalid capture time")
        if kind == "ping360":
            angle = int(packet["angle_grad"])
            profile = np.asarray(packet["profile"], dtype=np.float32)
            if not 0 <= angle < 400 or not profile.size or profile.ndim != 1 or not np.isfinite(profile).all():
                raise ValueError("Invalid sonar profile")
            bins = np.linspace(0, len(profile)-1, self.sweep.shape[1]).astype(int)
            intensity = np.maximum.reduceat(profile, bins).clip(0, 255).astype(np.uint8)
        fields = dict(imu=("gyro_rad_s", "accel_m_s2"), bar30=("pressure_pa",),
                      dvl=("velocity_frd_m_s", "altitude_m", "valid"), ping360=("angle_grad",))
        values = {k: packet[k] for k in ("seq", "capture_s", *fields[kind])}
        json.dumps(values, allow_nan=False)
        with self.lock:
            prev = self.data.get(kind)
            times = self.times[kind]
            if prev is not None:
                if packet["seq"] <= prev["seq"] or packet["capture_s"] < prev["capture_s"]:
                    times.clear()
                    self.gaps[kind] = 0
                    if kind == "ping360":
                        self.seen.fill(0)
                else:
                    self.gaps[kind] += packet["seq"] - prev["seq"] - 1
            if kind == "ping360":
                self.seen[angle] = now
                self.sweep[angle] = intensity
            times.append(now)
            self.data[kind] = values

    def snapshot(self):
        result = {}
        with self.lock:
            now = time.monotonic()
            for k, item in self.data.items():
                arrivals = self.times[k]
                age = now - arrivals[-1]
                hz = sum(t > now-2 for t in arrivals)/2
                result[k] = dict(**item, age_ms=round(age*1000), live=age < 1.,
                                 hz=hz if age < 1. else 0, gaps=self.gaps[k])
            sweep = self.sweep.copy()
            sweep[self.seen < now-9] = 0
            malformed = self.malformed
        return dict(streams=result, malformed=malformed,
                    sonar=base64.b64encode(sweep.tobytes()).decode("ascii"))


class ViewerWindow:
    """Read only the composited pixmap belonging to the simulator, never the root display."""

    def __init__(self):
        from Xlib import display
        self.d = display.Display()
        if not self.d.has_extension("Composite"):
            raise RuntimeError("XComposite required")
        self.window = None
        self.lock = threading.Lock()
        self.cached = None
        self.next_frame = 0.

    def _matches(self, window):
        from Xlib import X
        prop = window.get_full_property(self.d.intern_atom("_NET_WM_PID"), X.AnyPropertyType)
        if not prop or window.get_wm_class() != ("MuJoCo", "MuJoCo") or window.get_wm_name() != TITLE:
            return False
        proc = Path("/proc")/str(int(prop.value[0]))
        argv = (proc/"cmdline").read_bytes().split(b"\0")
        return ((proc/"cwd").resolve() == ROOT and b"--zenoh" in argv
                and any(a.endswith(b"uuv_mujoco/run_uuv_mujoco.py") for a in argv))

    def _find(self):
        tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True, timeout=3)
        for xid in re.findall(r'^\s*(0x[0-9a-f]+) "' + re.escape(TITLE) + r'": \("MuJoCo" "MuJoCo"\)', tree, re.M):
            w = self.d.create_resource_object("window", int(xid, 16))
            if self._matches(w):
                return w
        raise RuntimeError("Missing BlueROV2 viewer")

    def frame(self):
        from Xlib import X
        with self.lock:
            if self.cached is not None and time.monotonic() < self.next_frame:
                return self.cached
            try:
                if self.window is None:
                    self.window = self._find()
                if not self._matches(self.window):
                    raise RuntimeError("Window changed")
                p = self.window.composite_name_window_pixmap()
                try:
                    g = p.get_geometry()
                    w, h = g.width, g.height
                    if not (0 < w <= 8192 and 0 < h <= 8192 and g.depth in (24, 32)):
                        raise RuntimeError("Unexpected window format")
                    pixels = p.get_image(0, 0, w, h, X.ZPixmap, 0xffffffff).data
                finally:
                    p.free()
                frame = np.frombuffer(pixels, np.uint8).reshape(h, w, 4)
                if w > 1440:
                    frame = cv2.resize(frame, (1440, round(1440*h/w)))
                ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
                if not ok:
                    raise RuntimeError("JPEG failed")
                self.cached = jpg.tobytes()
                self.next_frame = time.monotonic() + .04
                return self.cached
            except Exception:
                self.cached = self.window = None
                raise


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        port = self.server.server_port
        if self.headers.get("Host") not in (f"127.0.0.1:{port}", f"localhost:{port}"):
            self.send_error(403)
            return
        path = self.path.partition("?")[0]
        if path == "/":
            self._send("text/html; charset=utf-8", Path(__file__).with_name("zenoh_view.html").read_bytes())
        elif path == "/health":
            self._send("text/plain", b"uuv-sim-zenoh")
        elif path == "/api/sensors":
            data = self.server.monitor.snapshot()
            self._send("application/json", json.dumps(data, allow_nan=False).encode())
        elif path == "/frame.jpg":
            try:
                frame = self.server.viewer.frame()
            except Exception:
                self.send_error(503, "Viewer unavailable")
                return
            self._send("image/jpeg", frame)
        else:
            self.send_error(404)

    def _send(self, mime, data):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'; "
                         "img-src 'self' blob:; script-src 'unsafe-inline'; style-src 'unsafe-inline'")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    import zenoh

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--zenoh-port", type=int, default=7448)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    cfg = zenoh.Config()
    cfg.insert_json5("connect/endpoints", json.dumps([f"tcp/{LOOPBACK}:{args.zenoh_port}"]))
    cfg.insert_json5("listen/endpoints", '["tcp/127.0.0.1:0"]')
    cfg.insert_json5("scouting/multicast/enabled", "false")
    with ThreadingHTTPServer((LOOPBACK, args.port), Handler) as server:
        server.monitor = Monitor()
        server.viewer = ViewerWindow()
        with zenoh.open(cfg) as session:
            with session.declare_subscriber(KEY+"*", server.monitor.receive):
                print(f"Read-only viewer http://{LOOPBACK}:{args.port}/", flush=True)
                server.serve_forever()


if __name__ == "__main__":
    main()
