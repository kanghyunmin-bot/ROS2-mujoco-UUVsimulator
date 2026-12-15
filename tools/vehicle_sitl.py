"""Run one saved, validated VECTORED vehicle in an isolated local ArduSub session."""
from __future__ import annotations

import argparse
import asyncio
from html import escape
import json
import os
from pathlib import Path
import re
import signal
import time
from urllib.parse import urlsplit

from tools.vehicle_package import files_for_replay
from sim.runtime.vehicle_manifest import validate_vectored
from uuv_mujoco.sitl import simulation
from uuv_mujoco.viser_app import Console


def configuration(output: Path):
    """Validate completion, fingerprints, mixer geometry and installed sensors."""
    output = output.resolve()
    result = json.loads((output / "result.json").read_text())
    if result["kind"] not in ("import", "package") or result["requires_review"]:
        raise ValueError("Select a completed, reviewed custom vehicle")
    if files_for_replay(output) != result["hashes"]:
        raise ValueError("Saved vehicle or replay inputs changed")
    vehicle = output / "vehicle"
    manifest = json.loads((vehicle / "vehicle.json").read_text())
    report = json.loads((vehicle / "report.json").read_text())
    scene = (vehicle / manifest["scene"]).resolve()
    if not scene.is_relative_to(vehicle):
        raise ValueError("Vehicle scene must be inside the saved package")
    mix = validate_vectored(scene, manifest)
    if not all(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name) for name in mix["channels"]):
        raise ValueError("Thruster names must use letters, numbers, underscores or hyphens")
    return {"name": result["vehicle"], "scene": str(scene), "profile": report["variants"]["candidate"],
            "profile_file": str(vehicle / "profiles.json"),
            "thruster_file": str(vehicle / "thruster_performance.json"),
            "manifest": str(vehicle / "vehicle.json"), "mixer": mix}


def check_motion(sub, process, zenoh_port, motion):
    """Exercise one pulse and require measured displacement, sensors and PWM."""
    import zenoh
    from uuv_mujoco.pilot import Options, Pilot, ROOT

    cfg = zenoh.Config()
    cfg.insert_json5("mode", '"client"')
    cfg.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{zenoh_port}"]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    with zenoh.open(cfg) as link:
        pilot = Pilot(sub, process, link, Options(engine="mujoco", zenoh_port=zenoh_port))
        with link.declare_subscriber(ROOT + "*", pilot.receive):
            try:
                started = False
                deadline = time.monotonic() + 35.
                while time.monotonic() < deadline:
                    pilot.tick()
                    if pilot.phase == "Ready" and not started:
                        pilot.events.put(motion)
                        started = True
                    if started and pilot.done:
                        if len(pilot.results) != 1 or not pilot.results[0]["passed"]:
                            raise RuntimeError(f"{motion} motion check failed: {pilot.results}")
                        return pilot.results[0]
                    time.sleep(.01)
                raise RuntimeError(f"{motion} motion check timed out")
            finally:
                if pilot.busy and pilot.phase != "Disarming":
                    pilot.stop()


class CustomConsole(Console):
    """Serve the standard control station with truthful custom-vehicle labels."""

    def __init__(self, pilot, port, vehicle, names, *, scene=None):
        super().__init__(pilot, port, viewer_mode="none")
        self.scene_path = scene
        self.vehicle = vehicle
        self.names = names

    def _request(self, ws, request):
        path = urlsplit(request.path).path
        if (path == "/scene" and self.scene_path is None) or path.startswith("/calibrat"):
            return ws.respond(404, "The custom vehicle station uses instruments")
        response = super()._request(ws, request)
        if path == "/" and response is not None and response.status_code == 200:
            data = escape(json.dumps(dict(name=self.vehicle, channels=self.names, pool=self.scene_path is not None)))
            response.body = response.body.replace(b"<body ", f'<body data-vehicle="{data}" '.encode(), 1)
            del response.headers["Content-Length"]
            response.headers["Content-Length"] = str(len(response.body))
        return response


def run_station(sub, process, zenoh_port, station_port, info):
    """Display the generated scene and instruments on localhost."""
    import zenoh
    from uuv_mujoco.pilot import Options, Pilot, ROOT
    from uuv_mujoco.viser_app import _request_servo_stream

    cfg = zenoh.Config()
    cfg.insert_json5("mode", '"client"')
    cfg.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{zenoh_port}"]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    _request_servo_stream(sub)
    with zenoh.open(cfg) as link:
        pilot = Pilot(sub, process, link, Options(engine="mujoco", zenoh_port=zenoh_port))
        with link.declare_subscriber(ROOT + "*", pilot.receive):
            try:
                scene = info["scene"] if info["mixer"]["pool_view"] else None
                console = CustomConsole(pilot, station_port, info["name"], info["mixer"]["channels"], scene=scene)
                asyncio.run(console.run())
            finally:
                if pilot.busy and pilot.phase != "Disarming":
                    pilot.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--check", action="store_true", help="Connect and check servo and flight-controller telemetry, then exit")
    parser.add_argument("--check-motion", action="store_true", help="Also run a bounded local forward pulse and disarm")
    parser.add_argument("--station", action="store_true", help="Open the local control station with the generated model and live instruments")
    parser.add_argument("--station-port", type=int, default=8779)
    parser.add_argument("--pulse", choices=("Forward", "Reverse", "Right", "Left", "Up", "Down",
                                             "Yaw R", "Yaw L", "Roll R", "Roll L"),
                        help="Run one local motion pulse, verify it and disarm")
    parser.add_argument("--instance", type=int, default=79)
    parser.add_argument("--sdk-port", type=int, default=14651)
    parser.add_argument("--sim-port", type=int, default=9114)
    parser.add_argument("--zenoh-port", type=int, default=7553)
    parser.add_argument("--thruster-voltage", type=float, required=True,
                        help="Constant simulated ESC voltage in V, within the measured thrust table")
    parser.add_argument("--ardupilot-root", default=os.environ.get("ARDUPILOT_ROOT"))
    args = parser.parse_args()
    if not args.ardupilot_root:
        parser.error("Set ARDUPILOT_ROOT to the local ArduPilot checkout")
    try:
        info = configuration(args.output)
        if not 10 <= args.thruster_voltage <= 20:
            raise ValueError("Choose a measured ESC voltage between 10 and 20 V")
        command = ["--headless", "--no-ping360", "--engine", "mujoco", "--vehicle", "custom", "--sitl-mixer", "vectored",
                   "--scene", info["scene"], "--vehicle-manifest", info["manifest"],
                   "--profile-file", info["profile_file"], "--profile", info["profile"],
                   "--thruster-perf-file", info["thruster_file"], "--thruster-voltage", str(args.thruster_voltage),
                   "--sitl-instance", str(args.instance)]
        if args.station and (args.check or args.check_motion or args.pulse):
            raise ValueError("Choose the station or a finite check")
        if not 1 <= args.station_port < 65535:
            raise ValueError("Invalid station port")
        if args.check_motion or args.pulse or args.station:
            command.extend(["--zenoh", "--zenoh-manual", "--zenoh-port", str(args.zenoh_port), "--render-frames"])
        print(json.dumps(info, indent=2), flush=True)
        with simulation(args.ardupilot_root, sdk_port=args.sdk_port, sim_port=args.sim_port,
                        sim_args=command) as (sub, process):
            from mavsdk.plugins.param import Param
            parameters = Param(sub.system)
            if parameters.get_param_int("FRAME_CONFIG") != 1:
                raise RuntimeError("Managed ArduSub is not using the VECTORED mixer")
            for index in range(1, 7):
                if parameters.get_param_int(f"MOT_{index}_DIRECTION") != 1:
                    raise RuntimeError(f"Managed ArduSub motor {index} is reversed")
                if (parameters.get_param_int(f"SERVO{index}_FUNCTION") != 32 + index
                        or parameters.get_param_int(f"SERVO{index}_REVERSED") != 0):
                    raise RuntimeError(f"Managed ArduSub servo {index} is remapped or reversed")
            sub.read("ATTITUDE")
            servo = sub.read("SERVO_OUTPUT_RAW")
            if not all(isinstance(servo.get(f"servo{i}_raw"), int) for i in range(1, 7)):
                raise RuntimeError("Six motor telemetry channels are required")
            sub.check_link()
            if process.poll() is not None:
                raise RuntimeError("Simulation exited before telemetry was checked")
            print("[vehicle-sitl] connected, six servo channels and COMMAND_ACK verified", flush=True)
            if args.station:
                run_station(sub, process, args.zenoh_port, args.station_port, info)
            elif args.check_motion or args.pulse:
                motion = args.pulse or "Forward"
                print("[vehicle-sitl] motion pulse", json.dumps(check_motion(sub, process, args.zenoh_port, motion)), flush=True)
            if not (args.check or args.check_motion or args.pulse or args.station):
                while process.poll() is None:
                    if not sub.system.is_connected():
                        raise ConnectionError("ArduSub connection lost")
                    time.sleep(.25)
                raise RuntimeError("Simulation exited unexpectedly")
    except (ValueError, KeyError, OSError, RuntimeError) as exc:
        parser.exit(1, f"Vehicle SITL: {exc}\n")


if __name__ == "__main__":
    def _interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _interrupt)
    try:
        main()
    except KeyboardInterrupt:
        pass
