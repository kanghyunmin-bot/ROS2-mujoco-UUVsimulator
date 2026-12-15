"""BlueROV2 web controls and instruments with a separate MuJoCo Viewer or optional Viser."""
import argparse
import asyncio
from collections import deque
from importlib.util import find_spec
import json
import math
from pathlib import Path
import signal
import time
from urllib.parse import urlsplit

from .calibration_jobs import VehicleJobs
from .physics.engines import DEFAULT_ENGINE, ENGINES
from .pilot import MOVES, Options, SCENE, bench
from .station_viewer import NativeViewer
from .viser_scene import PoolScene

STATIC = Path(__file__).with_name("station")
SENSORS = ("imu", "bar30", "dvl", "ping360")
VIEWER_MODES = ("mujoco", "viser", "none")


def panel(pilot):
    """Sample telemetry. Never substitute pose, commanded sticks or zeros for missing sensors."""
    def packet(key):
        return pilot.latest.get(key, {}) if pilot.fresh(key) else {}

    def fcu(message, names):
        try:
            row = pilot.sub.read(message, timeout=0, max_age=.2 if message=="SERVO_OUTPUT_RAW" else .6)
            values = [row[key] for key in names]
            if all(math.isfinite(v) for v in values):
                return values
        except (TimeoutError, KeyError, TypeError):
            pass
        return None

    from .physics.engines import _use_cuda_graph

    stamp = time.monotonic()
    vehicle, power = packet("vehicle"), packet("battery")
    imu, bar, dvl, ping = map(packet, SENSORS)
    valid = dvl.get("valid")
    clock = packet("clock")
    frame = pilot.frame if stamp - pilot.last_frame < .4 else None
    angle = ping.get("angle_grad")
    attitude = fcu("ATTITUDE", ("roll", "pitch", "yaw"))
    return dict(
        stamp=stamp, sim=clock.get("sim_ns"), phase=pilot.phase, status=pilot.status,
        online=bool(clock and vehicle.get("connected") and frame is not None),
        armed=vehicle.get("armed"), manual=pilot.manual, engine=pilot.options.engine,
        device=pilot.options.device,
        cuda_graph=_use_cuda_graph(pilot.options.engine, pilot.options.device, pilot.options.cuda_graph),
        enabled=vehicle.get("manual_enabled"), feedback=vehicle.get("manual_active"),
        input_seq=vehicle.get("last_manual_seq"), rejected=vehicle.get("rejected"),
        result=pilot.results[-1] if pilot.results else None,
        sensor_seq=[s.get("seq") for s in (imu, bar, dvl, ping)],
        capture=[s.get("capture_s") for s in (imu, bar, dvl)],
        gyro=imu.get("gyro_rad_s"), accel=imu.get("accel_m_s2"),
        frd=dvl.get("velocity_frd_m_s") if valid else None,
        alt=dvl.get("altitude_m") if valid else None,
        pressure=bar.get("pressure_pa"), ping=None if angle is None else .9*angle,
        power=power.get("power_w"), amps=power.get("current_a"), volts=power.get("voltage_v"),
        attitude=[math.degrees(a) for a in attitude] if attitude else None,
        pwm=fcu("SERVO_OUTPUT_RAW", [f"servo{i}_raw" for i in range(1,7)]),
        force=frame[-6:].round(3).tolist() if frame is not None else None,
    )


def _check_live_clock(row):
    """Require a measured simulation clock before accepting a new live CUDA maneuver."""
    if row["device"] != "cuda" or row["armed"] is not False or not row["enabled"]:
        return
    ratio = row["rtf"]
    if ratio is None or not math.isfinite(ratio) or ratio < .8:
        row["enabled"] = False
        row["status"] = ("Waiting for the CUDA simulation clock" if ratio is None else
                         "Slow CUDA clock. Check GPU load and enable CUDA Graph before starting control.")


def _request_servo_stream(sub):
    # Request 20 Hz on the local simulated FCU so released sticks do not leave
    # the previous PWM visible until the next slow default status packet.
    from mavsdk.plugins.mavlink_direct import MavlinkMessage
    if not getattr(sub, "_plant_socket", None):
        raise RuntimeError("Local SITL required")
    fields = dict(command=511, param1=36, param2=50000, target_system=sub._sysid, target_component=1)
    request = MavlinkMessage(message_name="COMMAND_LONG", target_system_id=sub._sysid,
                             target_component_id=1, fields_json=json.dumps(fields))
    reply = sub._direct.send_command(request)
    ack = json.loads(reply.fields_json)
    if (reply.message_name != "COMMAND_ACK" or reply.system_id != sub._sysid or reply.component_id != 1
            or ack.get("command") != 511 or ack.get("result") != 0):
        raise RuntimeError(f"SERVO_OUTPUT_RAW rate request failed: {ack}")
    print("[station] FCU accepted SERVO_OUTPUT_RAW at 20 Hz", flush=True)


class Console:
    """Coordinate one operator and any number of observers on one SSH forward."""

    def __init__(self, pilot, port, *, offline=False, viewer_mode="mujoco"):
        if viewer_mode not in VIEWER_MODES:
            raise ValueError("Invalid station viewer")
        self.viewer_mode = viewer_mode
        self.native = None
        self.has_viser = not offline and find_spec("viser") is not None
        self.offline = offline
        self.pilot, self.port = pilot, port
        self.vehicles = VehicleJobs()
        self.owner = None
        self.viewer = self.scene = None
        self.scene_path = SCENE
        self.show_path = True
        self.samples = deque(maxlen=24)
        self.screen = {}
        self.next_sample = 0.
        self.clients = set()
        self._imu_seq = -1

    def command(self, client, msg):
        """Only the active browser may steer. All local clients may stop the simulation."""
        p = self.pilot
        if not isinstance(msg, dict):
            return
        action = msg.get("action")
        if action == "Stop":
            p.events.put("Stop")
            return
        stamp = msg.get("stamp")
        if type(stamp) not in (int, float) or not 0 <= time.monotonic() - stamp < .25:
            return
        if action == "sticks":
            if self.owner is client:
                p.steer(msg.get("axes"), stamp)
        elif action in ("Pool", "Orbit", "Side") and self.scene:
            self.scene.view(action)
        elif action == "trail" and type(msg.get("value")) is bool:
            self.show_path = msg["value"]
        elif (action in (*MOVES, "Manual", "Test all") and p.phase == "Ready"
              and self.owner is None and self.screen.get("online")
              and self.screen.get("armed") is False and self.screen.get("enabled")):
            self.owner = client
            p.events.put(action)

    def update(self):
        """Keep the local view live without a browser and sample instruments at 20 Hz."""
        p = self.pilot
        p.tick()
        if not p.busy:
            self.owner = None
        if self.native is not None:
            self.native.update(p.frame)
        if self.viewer and self.viewer.get_clients():
            self.scene.draw(p.frame)
            track = self.scene.track
            if track is not None and track.visible != self.show_path:
                track.visible = self.show_path
        now = time.monotonic()
        if now < self.next_sample or not self.clients:
            return
        self.next_sample = now + .05
        row = panel(p)
        # Preserve every delivered IMU sample between screen refreshes.
        row["imu_batch"] = []
        while self.pilot.imu_queue:
            sample = self.pilot.imu_queue.popleft()
            if sample["seq"] > self._imu_seq:
                row["imu_batch"].append([sample["capture_s"], sample["gyro_rad_s"], sample["accel_m_s2"]])
                self._imu_seq = sample["seq"]
        self.samples.append(row)
        first = self.samples[0]
        dt = row["stamp"] - first["stamp"]
        row["rates"] = [round((v-u)/dt, 1) if u is not None and v is not None and dt > .75 and v >= u else None
                        for u,v in zip(first["sensor_seq"],row["sensor_seq"])]
        t0, t1 = first["sim"], row["sim"]
        row["rtf"] = (t1-t0)/1e9/dt if t0 is not None and t1 is not None and dt > .75 and t1 >= t0 else None
        _check_live_clock(row)
        row["view"] = self.scene.camera_mode if self.scene else "Orbit"
        row["trail"] = self.show_path
        row["scene"] = bool(self.viewer and self.viewer.get_clients())
        row["native_viewer"] = self.native.status if self.native is not None else "off"
        self.screen = row

    async def _send(self, ws):
        last = None
        while True:
            row = self.screen
            if row and row is not last:
                await ws.send(json.dumps(dict(row, mine=ws is self.owner), allow_nan=False, separators=(",", ":")))
                last = row
            await asyncio.sleep(.02)

    async def _control(self, ws):
        self.clients.add(ws)
        sender = asyncio.create_task(self._send(ws))
        try:
            async for raw in ws:
                if not isinstance(raw, str) or len(raw) > 512:
                    continue
                try:
                    self.command(ws, json.loads(raw))
                except (ValueError, OverflowError, RecursionError):
                    continue
        finally:
            self.clients.discard(ws)
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)
            if self.owner is ws:
                self.pilot.events.put("Stop")
                self.owner = None

    def _open_scene(self):
        import viser
        if self.viewer is None:
            self.viewer = viser.ViserServer(host="127.0.0.1", port=self.port+1, verbose=False)
            self.viewer.gui.configure_theme(dark_mode=True, show_logo=False, show_share_button=False)
            self.viewer.gui.main_panel.minimize()
            self.scene = PoolScene(self.viewer, self.scene_path)

    async def _render(self, ws):
        from websockets.asyncio.client import connect

        async def relay(source, destination):
            async for message in source:
                await destination.send(message)

        self._open_scene()
        url = f"ws://127.0.0.1:{self.viewer.get_port()}/"
        async with connect(url, proxy=None, compression=None, max_size=None, close_timeout=1,
                           subprotocols=[ws.subprotocol] if ws.subprotocol else None) as upstream:
            tasks = {asyncio.create_task(relay(ws, upstream)), asyncio.create_task(relay(upstream, ws))}
            try:
                await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)

    async def _handle(self, ws):
        from websockets.exceptions import ConnectionClosed
        try:
            path = urlsplit(ws.request.path).path
            if path == "/calibrate":
                await self.vehicles.websocket(ws)
            elif path == "/scene":
                await self._render(ws)
            else:
                await self._control(ws)
        except ConnectionClosed:
            pass

    def _request(self, ws, request):
        from websockets.datastructures import Headers
        from websockets.http11 import Response
        host = request.headers.get("Host")
        if host not in (f"127.0.0.1:{self.port}", f"localhost:{self.port}"):
            return ws.respond(403, "Localhost only")
        path = urlsplit(request.path).path
        if path == "/scene" and not self.has_viser:
            return ws.respond(404, "Viser is unavailable")
        if request.headers.get("Upgrade", "").lower() == "websocket":
            allowed = ("/calibrate",) if self.offline else (
                "/calibrate", "/control", "/scene")
            if path in allowed and request.headers.get("Origin") == f"http://{host}":
                return None
            return ws.respond(403, "Local station only")
        if path == "/health":
            return ws.respond(200, "uuv-sim-station")
        if path == "/" and self.offline:
            path = "/calibration"
        if path in ("/calibration", "/calibration.js", "/calibration.css"):
            mime = {"/calibration": "text/html", "/calibration.css": "text/css",
                    "/calibration.js": "text/javascript"}[path]
            data = (STATIC / ("calibration.html" if path == "/calibration" else path[1:])).read_bytes()
        elif path == "/scene":
            import viser
            data = (Path(viser.__file__).parent / "client/build/index.html").read_bytes()
            mime = "text/html"
        elif path in ("/", "/station.css", "/station.js"):
            mime = {"/":"text/html", "/station.css":"text/css", "/station.js":"text/javascript"}[path]
            data = (STATIC / (path[1:] or "index.html")).read_bytes()
            if path == "/":
                extra = "" if self.has_viser else ' data-viser="unavailable"'
                data = data.replace(b"<body>", f'<body data-viewer="{self.viewer_mode}"{extra}>'.encode(), 1)
        else:
            return ws.respond(404, "Not found")
        headers = Headers({"Content-Type": mime+"; charset=utf-8", "Content-Length": str(len(data)),
                           "Cache-Control": "no-store", "Connection": "close", "X-Frame-Options": "SAMEORIGIN"})
        return Response(200, "OK", headers, data)

    async def run(self):
        """Expose the instruments and the optional Viser client on one loopback port."""
        from websockets.asyncio.server import serve
        def protocol(ws, offered):
            return next((v for v in offered if v.startswith("viser-v")), None)
        try:
            async with serve(self._handle, "127.0.0.1", self.port, process_request=self._request,
                             select_subprotocol=protocol, compression=None, max_size=65536,
                             close_timeout=1, ping_timeout=10):
                print(f"[station] http://127.0.0.1:{self.port}/", flush=True)
                if self.offline:
                    await asyncio.Future()
                if self.viewer_mode == "mujoco":
                    self.native = NativeViewer(self.scene_path)
                    self.native.start()
                    if self.native.status == "unavailable":
                        print("[station] No local viewer. Web instruments remain available.", flush=True)
                while True:
                    self.update()
                    await asyncio.sleep(.01)
        finally:
            if self.native is not None:
                self.native.close()
            self.vehicles.stop()
            if self.viewer:
                self.viewer.stop()


def main():
    """Start local SITL with a manual control station on the forwarded port."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--viewer", choices=VIEWER_MODES, default="mujoco",
                        help="Start a separate MuJoCo window (default), open Viser in the browser, "
                             "or use none for instruments without a local window")
    parser.add_argument("--calibration-only", action="store_true", help="Serve offline builds without starting SITL")
    parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE)
    parser.add_argument("--profile", default="bluerov2_cfd")
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=None)
    args = parser.parse_args()
    if not 1 <= args.port < 65535:
        parser.error("Choose a valid port below 65535")
    if not args.calibration_only and args.viewer == "viser" and find_spec("viser") is None:
        parser.error("Install the optional web 3D client with make viser-setup")
    from .physics.engines import _use_cuda_graph
    try:
        graph = _use_cuda_graph(args.engine, args.device, args.cuda_graph)
    except ValueError as exc:
        parser.error(str(exc))
    options = Options(engine=args.engine, profile=args.profile, device=args.device, cuda_graph=graph, instance=75,
                      sdk_port=14642, sim_port=9106, zenoh_port=7550,
                      report=Path(f"logs/viser-{args.engine}.json"))
    def shutdown(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, shutdown)
    try:
        if args.calibration_only:
            asyncio.run(Console(None, args.port, offline=True).run())
            return
        with bench(options) as pilot:
            _request_servo_stream(pilot.sub)
            asyncio.run(Console(pilot, args.port, viewer_mode=args.viewer).run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
