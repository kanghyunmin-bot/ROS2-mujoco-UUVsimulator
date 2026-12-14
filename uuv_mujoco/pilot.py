"""Local, disarmed-by-default BlueROV2 motion checks and rendering telemetry.

Only managed, private SITL sessions created here can receive these commands.
The renderer never feeds joint or pose data back to navigation or sensors.
"""

from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
import json
import os
from pathlib import Path
import queue
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .physics.engines import DEFAULT_ENGINE
from .sitl import simulation

ROOT = "uuv/bluerov2/"
SCENE = Path(__file__).parent / "scenes/bluerov2_research_pool_scene.xml"
NEUTRAL = (0., 0., .5, 0.)
# Name, FRD pilot axis, sign and duration. Pitch is passive on VECTORED.
MOVES = {
    "Forward": (0, 1, 1.55), "Reverse": (0, -1, 1.55),
    "Right": (1, 1, 1.55), "Left": (1, -1, 1.55),
    "Up": (2, 1, 1.35), "Down": (2, -1, 1.35),
    "Yaw R": (3, 1, 1.30), "Yaw L": (3, -1, 1.30),
    "Roll R": (4, 1, 1.15), "Roll L": (4, -1, 1.15),
}


def _command(name):
    values = [*NEUTRAL, 0.]
    if name:
        axis, direction, _ = MOVES[name]
        values[axis] += direction * (.46, .46, .17, .37, .21)[axis]
    return values


def _rotation(frame):
    return Rotation.from_quat(frame[[6, 7, 8, 5]])


def score(name, frames, readings, motor_outputs):
    """Compare independent visual displacement and modeled sensor response."""
    axis, sign, _ = MOVES[name]
    a, b = frames[0], frames[-1]
    initial = _rotation(a)
    delta = initial.inv().apply(b[2:5] - a[2:5])
    angles = (initial.inv() * _rotation(b)).as_rotvec(degrees=True)
    change = float((delta[0], -delta[1], delta[2], -angles[2], angles[0])[axis])
    sensor = float(np.median(readings[len(readings)//3:])) if readings else None
    threshold = .05 if axis < 3 else 3.
    peak = np.max(np.abs(np.asarray(frames)[:, -6:]), axis=0)
    pwm = np.max(np.abs(np.asarray(motor_outputs) - 1500), axis=0) if motor_outputs else np.zeros(6)
    contacts = max(int(f[1]) for f in frames)
    active = slice(4, 6) if axis in (2, 4) else slice(0, 4)
    duration = float(b[0] - a[0])
    ok = bool(change*sign > threshold and sensor is not None and sensor*sign > .02
              and len(readings) >= 5 and abs(duration - MOVES[name][2]) <= .20
              and np.min(peak[active]) > .25 and np.min(pwm[active]) > 25 and contacts == 0)
    return dict(motion=name, passed=ok, delta=round(change, 4),
                unit="m" if axis < 3 else "deg", duration_s=round(duration, 3),
                sensor_median=None if sensor is None else round(sensor, 4),
                sensor="DVL m/s" if axis < 3 else "IMU rad/s", samples=len(readings),
                contacts=contacts, peak_n=np.round(peak, 3).tolist(), pwm_delta_us=pwm.tolist())


def _set_armed(sub, armed):
    """Request a normal state transition from the managed SITL, checking its ACK."""
    from mavsdk.plugins.mavlink_direct import MavlinkMessage
    if not getattr(sub, "_plant_socket", None):
        raise RuntimeError("A private simulation is required")
    fields = dict(command=400, param1=int(armed), target_system=sub._sysid, target_component=1)
    message = MavlinkMessage(message_name="COMMAND_LONG", target_system_id=sub._sysid,
                             target_component_id=1, fields_json=json.dumps(fields))
    reply = sub._direct.send_command(message)
    ack = json.loads(reply.fields_json)
    if (reply.message_name != "COMMAND_ACK" or reply.system_id != sub._sysid
            or reply.component_id != 1 or ack.get("command") != 400 or ack.get("result") != 0):
        raise RuntimeError(f"SITL rejected transition: {ack}")


@dataclass
class Options:
    """Isolated local process ports, engine and scenario for the interactive bench."""
    engine: str = DEFAULT_ENGINE
    profile: str = "bluerov2_cfd"
    instance: int = 74
    zenoh_port: int = 7549
    sdk_port: int = 14641
    sim_port: int = 9104
    report: Path | None = None
    device: str = "cpu"
    cuda_graph: bool | None = None


@contextmanager
def bench(options):
    """Own the lifetime of one local simulator and its pilot."""
    import zenoh
    from .physics.engines import _use_cuda_graph

    graph = _use_cuda_graph(options.engine, options.device, options.cuda_graph)
    args = ["--headless", "--scene", str(SCENE), "--vehicle", "bluerov2_standard",
            "--engine", options.engine, "--profile", options.profile,
            "--device", options.device, "--cuda-graph" if graph else "--no-cuda-graph",
            "--zenoh", "--zenoh-manual", "--zenoh-port", str(options.zenoh_port),
            "--sitl-instance", str(options.instance), "--render-frames"]
    cfg = zenoh.Config()
    cfg.insert_json5("mode", '"client"')
    cfg.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{options.zenoh_port}"]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    with simulation(os.environ["ARDUPILOT_ROOT"], sdk_port=options.sdk_port,
                    sim_port=options.sim_port, sim_args=args) as (sub, process), zenoh.open(cfg) as link:
        pilot = Pilot(sub, process, link, options)
        with link.declare_subscriber(ROOT+"*", pilot.receive):
            try:
                yield pilot
            finally:
                if pilot.busy:
                    pilot.stop()


class Pilot:
    """Run bounded manual pulses, sampling evidence separately from control."""

    def __init__(self, sub, process, link, options):
        self.sub, self.process, self.link, self.options = sub, process, link, options
        self.events = queue.SimpleQueue()
        self.latest, self.arrivals = {}, {}
        self.imu_queue = deque(maxlen=20)
        self.seq = 0
        self.frame = None
        self.last_frame = 0.
        self.phase = "Warmup"
        self.current = None
        self.until = time.monotonic() + 8
        self.pending = deque()
        self.results = []
        self.full = False
        self.last_send = 0.
        self.status = "Waiting for ArduSub"
        self.busy = False
        self.done = False
        self.peak_pitch = 0.
        self.manual = False
        self.sticks = NEUTRAL
        self.last_input = self.last_activity = 0.
        self._last_sample = -1
        self._last_sensor = -1

    def receive(self, sample):
        """Store incoming measurement and status packets by topic."""
        key = str(sample.key_expr).removeprefix(ROOT)
        if key in ("clock", "battery", "dvl", "bar30", "imu", "ping360", "vehicle"):
            self.latest[key] = json.loads(sample.payload.to_bytes())
            self.arrivals[key] = time.monotonic()
            if key == 'imu':
                self.imu_queue.append(self.latest[key])

    def fresh(self, key):
        """Return whether a packet has arrived within the topic's time limit."""
        return key in self.arrivals and time.monotonic() - self.arrivals[key] < (2.5 if key == "battery" else 1.)

    def steer(self, axes, stamp):
        """Accept only fresh, ordered sticks belonging to the armed simulation."""
        now = time.monotonic()
        if not (self.manual and self.phase == "Manual" and self.last_input < stamp <= now
                and now - stamp < .25 and isinstance(axes, (list, tuple)) and len(axes) == 4
                and all(type(v) in (float, int) and -1 <= v <= 1 for v in axes)):
            return False
        x, y, up, yaw = axes
        # Keep the same full-scale inputs as the directional tests.
        self.sticks = (.46*x, .46*y, .5 + .17*up, .37*yaw)
        self.last_input = stamp
        if self.sticks != NEUTRAL:
            self.last_activity = now
        return True

    def _send(self, name=None, axes=None):
        self.seq += 1
        x, y, z, r, roll = _command(name) if axes is None else (*axes, 0.)
        row = dict(seq=self.seq, monotonic_s=time.monotonic(), x=x, y=y, z=z, r=r)
        if roll:
            row["roll"] = roll
        self.link.put(ROOT+"cmd/manual", json.dumps(row).encode())
        self.last_send = time.monotonic()

    def _read_frame(self):
        while True:
            try:
                frame = np.frombuffer(self.sub._plant_socket.recv(65536), dtype="<f8")
            except BlockingIOError:
                return
            if len(frame) < 15 or not np.isfinite(frame).all():
                raise RuntimeError("Invalid local render frame")
            self.frame = frame
            self.last_frame = time.monotonic()

    def _sample(self):
        if self.frame[0] == self._last_sample:
            return
        self._last_sample = self.frame[0]
        self.frames.append(self.frame)
        self.peak_pitch = max(self.peak_pitch, abs(_rotation(self.frame).as_euler("xyz", degrees=True)[1]))
        axis = MOVES[self.current][0]
        name = "dvl" if axis < 3 else "imu"
        packet = self.latest.get(name, {})
        if self.fresh(name) and packet.get("seq") != self._last_sensor:
            self._last_sensor = packet["seq"]
            if axis < 3 and packet.get("valid"):
                self.readings.append(packet["velocity_frd_m_s"][axis] * (-1 if axis == 2 else 1))
            elif axis >= 3:
                gyro = packet["gyro_rad_s"]
                self.readings.append(-gyro[2] if axis == 3 else gyro[0])
        try:
            output = self.sub.read("SERVO_OUTPUT_RAW", timeout=0, max_age=.6)
            self.motors.append([output[f"servo{i}_raw"] for i in range(1, 7)])
        except TimeoutError:
            pass

    def stop(self):
        """Cancel the sequence, send neutral, then request a normal disarm."""
        self.sticks = NEUTRAL
        self.pending.clear()
        self.current = None
        self._send()
        self.phase, self.status = "Disarming", "Awaiting disarm"
        self.disarm_at = time.monotonic()
        self.until = self.disarm_at + 4.
        self.busy = True
        _set_armed(self.sub, False)

    def _begin(self, request, now):
        self.manual = request == "Manual"
        self.full = request == "Test all"
        self.pending = deque() if self.manual else deque(MOVES if self.full else [request])
        self.results, self.peak_pitch = [], 0.
        self.done = False
        self.busy = True
        self.phase, self.status = "Arming", "Waiting for heartbeat"
        self.until = now + 5.
        self._send()
        _set_armed(self.sub, True)

    def _complete(self):
        self.busy = False
        self.phase = "Ready"
        self.done = True
        if self.manual:
            self.manual = False
            self.status = "Manual stopped"
            return
        ok = sum(r["passed"] for r in self.results)
        count = len(MOVES) if self.full else 1
        self.status = f"{ok}/{count} passed" if len(self.results) == count else f"Stopped · {len(self.results)}/{count} run"
        if self.full and len(self.results) == len(MOVES):
            from .physics.engines import _use_cuda_graph
            data = dict(engine=self.options.engine, profile=self.options.profile,
                        device=self.options.device,
                        cuda_graph=_use_cuda_graph(self.options.engine, self.options.device, self.options.cuda_graph),
                        vehicle="bluerov2_standard", armed=False, passed=ok,
                        peak_pitch_deg=round(float(self.peak_pitch), 3), motions=self.results)
            if self.options.report:
                path = self.options.report
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
            print(f"[motion] {self.status} • pitch peak {self.peak_pitch:.2f} deg • disarmed", flush=True)

    def tick(self):
        """Advance one iteration and fail closed when the local session is lost."""
        if self.process.poll() is not None:
            raise RuntimeError("Local physics process exited")
        self._read_frame()
        now = time.monotonic()
        vehicle = self.latest.get("vehicle", {})
        online = (self.fresh("vehicle") and vehicle.get("connected") and
                  self.fresh("clock") and now - self.last_frame < 1.)
        armed = vehicle.get("armed")
        if self.phase == "Warmup" and now >= self.until and online and armed is False:
            self.phase, self.status = "Ready", "Choose a pulse or run all axes"
        while not self.events.empty():
            event = self.events.get()
            if event == "Stop":
                if self.busy and self.phase != "Disarming":
                    self.stop()
                return
            if self.phase == "Ready" and online and armed is False and event in (*MOVES, "Test all", "Manual"):
                self._begin(event, now)
        if not self.busy:
            return
        if self.phase == "Disarming":
            if online and armed is False:
                try:
                    heartbeat = self.sub.read("HEARTBEAT", timeout=0, max_age=now - self.disarm_at)
                except TimeoutError:
                    heartbeat = None
                if heartbeat and not (heartbeat["base_mode"] & 128):
                    self._complete()
                    return
            if now > self.until:
                raise RuntimeError("Disarm unconfirmed, stopping local SITL")
            return
        if not online:
            self.stop()
            return
        if self.phase == "Arming":
            if armed:
                if self.manual:
                    self.phase, self.status = "Manual", "Manual control"
                    self.last_input = self.last_activity = now
                    self.sticks = NEUTRAL
                else:
                    self.phase, self.until = "Settle", now + .75
            elif now > self.until:
                self.stop()
                return
        elif not armed:
            self.stop()
            return
        if self.phase == "Manual":
            age = now - self.last_input
            if age >= 1. or now - self.last_activity >= 30.:
                self.stop()
                return
            if age >= .25:
                self.sticks = NEUTRAL
            if now - self.last_send >= .038:
                self._send(axes=self.sticks)
            return
        if self.phase == "Settle" and now >= self.until:
            if not self.pending:
                self.stop()
                return
            self.current = self.pending.popleft()
            self.frames, self.readings, self.motors = [], [], []
            self._last_sensor = -1
            self.phase = "Moving"
            self.status = (f"{len(self.results)+1}/{len(MOVES)} · " if self.full else "") + self.current
            self.until = now + MOVES[self.current][2]
        if self.phase == "Moving":
            self._sample()
            if now >= self.until:
                self._send()
                row = score(self.current, self.frames, self.readings, self.motors)
                self.results.append(row)
                print("[motion]", json.dumps(row), flush=True)
                self.current = None
                self.phase, self.until = "Settle", now + (2.4 if self.pending else 1.2)
                self.status = f"{row['motion']}  {row['delta']:+.2f} {row['unit']}"
        if now - self.last_send >= .038:
            self._send(self.current)
