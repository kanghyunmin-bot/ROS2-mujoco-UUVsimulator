"""Interactive MuJoCo pool view. All control is confined to a local SITL instance."""

import argparse
from collections import deque
from pathlib import Path
import signal
import time

import numpy as np

from .pilot import Options, SCENE, bench
from .viser_scene import PoolScene


def panel(pilot):
    """Display measured data only, hiding stale readings."""
    def packet(name):
        return pilot.latest.get(name, {}) if pilot.fresh(name) else {}

    def fmt(value, unit="", digits=2):
        return "—" if value is None else f"{value:.{digits}f} {unit}"

    dvl, pressure, power = packet("dvl"), packet("bar30"), packet("battery")
    gyro, ping, clock = packet("imu"), packet("ping360"), packet("clock")
    if not dvl.get("valid"):
        dvl = {}
    speeds = dvl.get("velocity_frd_m_s")
    rates = gyro.get("gyro_rad_s")
    pa = pressure.get("pressure_pa")
    live = sum(pilot.fresh(n) for n in ["imu", "bar30", "dvl", "ping360"])
    sec = clock.get("sim_ns", 0)*1e-9
    rows = [
        ("DVL speed", fmt(np.linalg.norm(speeds) if speeds else None, "m/s")),
        ("Altitude", fmt(dvl.get("altitude_m"), "m")),
        ("Bar30", fmt(pa/1000 if pa else None, "kPa")),
        ("IMU yaw rate", fmt(-np.degrees(rates[2]) if rates else None, "°/s", 1)),
        ("Ping360", fmt(ping["angle_grad"]*.9 if ping else None, "°", 1)),
        ("Power est.", fmt(power.get("power_w"), "W", 1)),
    ]
    cards = "".join(f'<div><div style="color:#91acbe;font-size:11px">{k}</div>'
                    f'<b style="font:500 15px monospace;color:#e4f6fa">{v}</b></div>' for k, v in rows)
    return (f'<div style="background:#102431;border:1px solid #2a495b;padding:12px;border-radius:9px">'
            f'<div style="color:#61ded0;font-size:12px;font-weight:600">ZENOH　{live}/4'
            f'<span style="float:right;color:#9dbbcc">{sec:.1f} s</span></div>'
            f'<div style="margin-top:8px;display:grid;grid-template-columns:1fr 1fr;gap:9px">{cards}</div></div>')


class Console:
    """Translate UI events to finite commands and camera presets on the main thread."""

    def __init__(self, server, pilot):
        self.pilot = pilot
        self.server = server
        self.camera = deque(maxlen=1)
        self.last = 0.
        self.last_state = None
        self.scene = PoolScene(server, SCENE)
        gui = server.gui
        gui.main_panel.dock_right()
        gui.configure_theme(control_width="medium", dark_mode=True,
                            show_logo=False, show_share_button=False, brand_color=(14,155,157))
        gui.set_panel_label("UUV-SIM   /   BlueROV2")
        self.badge = gui.add_html("Starting")
        self.presets = gui.add_button_group("View", ("Orbit", "Side", "Pool"))
        self.presets.on_click(lambda e: self.camera.append(e.target.value))
        self.info = gui.add_html(panel(pilot))
        for title, actions in (("Surge", ("Forward", "Reverse")), ("Sway", ("Left", "Right")),
                               ("Heave", ("Up", "Down")), ("Yaw", ("Yaw L", "Yaw R")),
                               ("Roll", ("Roll L", "Roll R"))):
            button = gui.add_button_group(title, actions)
            button.on_click(lambda e: pilot.events.put(e.target.value))
        check = gui.add_button("Test all  ·  10 directions", color="teal", disabled=True)
        check.on_click(lambda _: pilot.events.put("Test all"))
        self.check = check
        self.stop = gui.add_button("Stop & disarm", color="red", disabled=True)
        self.stop.on_click(lambda _: pilot.events.put("Stop"))
        self.summary = gui.add_html("")
        self.trail = gui.add_checkbox("Show path", initial_value=True)
        gui.add_markdown("**Local SITL only** · One click runs one short input. Drag to orbit, scroll to zoom.")
        server.on_client_disconnect(self._disconnect)

    def _disconnect(self, _):
        if self.pilot.busy and not self.server.get_clients():
            self.pilot.events.put("Stop")

    def update(self):
        """Refresh the 3D view and the lower-rate instrument panel."""
        p = self.pilot
        if self.camera:
            self.scene.view(self.camera.popleft())
        self.scene.draw(p.frame)
        if self.scene.track is not None and self.scene.track.visible != self.trail.value:
            self.scene.track.visible = self.trail.value
        now = time.monotonic()
        if now - self.last < .2:
            return
        self.last = now
        self.info.content = panel(p)
        vehicle = p.latest.get("vehicle", {})
        online = (p.fresh("vehicle") and vehicle.get("connected") and p.fresh("clock")
                  and now - p.last_frame < 1.)
        state = (p.phase, p.status, bool(online), vehicle.get("armed"), len(p.results))
        if state == self.last_state:
            return
        self.last_state = state
        ready = p.phase == "Ready" and online and vehicle.get("armed") is False
        self.check.disabled = not ready
        self.stop.disabled = not p.busy
        label = "Offline" if not online else ("Armed" if vehicle.get("armed") else "Disarmed")
        tint = "#f4b658" if p.busy or not online else "#56dace"
        engine = "MuJoCo" if p.options.engine == "mujoco" else "Newton CPU"
        self.badge.content = (f'<div style="font-size:12px;color:#a9bdcb">{engine}　/　ArduSub SITL'
                              f'<b style="float:right;color:{tint}">● {label}</b></div>'
                              f'<div style="font-size:16px;font-weight:600;margin-top:5px">{p.status}</div>')
        if p.results:
            r = p.results[-1]
            mark = "PASS" if r["passed"] else "CHECK"
            self.summary.content = (f'<div style="color:#bdd5dc;font:12px monospace">{mark}　'
                                    f'{r["motion"]}　{r["delta"]:+.3f} {r["unit"]}</div>')
        else:
            self.summary.content = ""


def main():
    """Start the optional viewer on loopback and own the local simulated FCU."""
    import viser
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--engine", choices=("mujoco", "newton"), default="mujoco")
    parser.add_argument("--profile", default="bluerov2_cfd")
    args = parser.parse_args()
    options = Options(engine=args.engine, profile=args.profile, instance=75,
                      sdk_port=14642, sim_port=9106, zenoh_port=7550,
                      report=Path(f"logs/viser-{args.engine}.json"))
    def shutdown(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, shutdown)
    server = viser.ViserServer(host="127.0.0.1", port=args.port, label="UUV-SIM")
    try:
        if server.get_port() != args.port:
            raise RuntimeError(f"TCP port {args.port} is already in use")
        with bench(options) as pilot:
            ui = Console(server, pilot)
            print(f"[viser] Ready at http://127.0.0.1:{args.port}/", flush=True)
            while True:
                pilot.tick()
                ui.update()
                time.sleep(.01)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


if __name__ == "__main__":
    main()
