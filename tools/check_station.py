"""Exercise an isolated SITL control station and measure delivered Zenoh simulation time."""
import argparse
import json
import math
from pathlib import Path
from time import monotonic
from urllib.request import ProxyHandler, build_opener

from websockets.sync.client import connect

from tools.check_zenoh import PREFIX, client
from tools.station_observations import Delivery
from uuv_mujoco.physics.engines import DEFAULT_ENGINE, ENGINES


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def drive_dynamic(state, read, send, seconds):
    """Refresh a bounded manual command and verify fresh, changing feedback."""
    started = monotonic()
    first_stamp = last_stamp = float(state["stamp"])
    require(math.isfinite(first_stamp), "Invalid panel timestamp")
    first_seq = state["input_seq"]
    if first_seq is None:
        first_seq = -1  # The first vehicle heartbeat may precede the initial manual command.
    require(type(first_seq) is int, "Invalid manual input sequence")
    initial_pwm = state["pwm"]
    require(isinstance(initial_pwm, list) and len(initial_pwm) == 6, "Missing PWM feedback")
    previous_pwm = initial_pwm
    pwm_changes = samples = 0
    max_stamp_gap = 0.
    while monotonic() - started < seconds:
        require(state["mine"] and state["armed"] and state["online"] and state["phase"] == "Manual",
                "Manual control lost")
        age = monotonic() - last_stamp
        require(0. <= age < .25, "Stale manual control feedback")
        elapsed = monotonic() - started
        axes = [amplitude * math.sin(2. * math.pi * elapsed / period + phase)
                for amplitude, period, phase in ((.25, 17., .4), (.15, 23., 1.2),
                                                  (.08, 29., 2.), (.12, 31., 2.8))]
        send("sticks", state, axes=axes)
        state = read()
        require(state["mine"] and state["armed"] and state["online"] and state["phase"] == "Manual",
                "Manual control lost")
        stamp = float(state["stamp"])
        require(math.isfinite(stamp) and stamp > last_stamp, "Panel timestamps are not increasing")
        max_stamp_gap = max(max_stamp_gap, stamp - last_stamp)
        require(stamp - last_stamp < .25, "Stale manual control feedback")
        last_stamp = stamp
        pwm = state["pwm"]
        require(isinstance(pwm, list) and len(pwm) == 6, "Missing PWM feedback")
        pwm_changes += pwm != previous_pwm
        previous_pwm = pwm
        samples += 1
    elapsed = monotonic() - started
    require(samples >= 2 and pwm_changes > 0, "No changing PWM feedback")
    require(type(state["input_seq"]) is int and state["input_seq"] > first_seq,
            "Manual input sequence did not advance")
    result = dict(start_monotonic_s=started, elapsed_s=elapsed, samples=samples, pwm_changes=pwm_changes,
                  initial_pwm=initial_pwm, final_pwm=state["pwm"],
                  first_input_seq=first_seq, last_input_seq=state["input_seq"],
                  first_panel_stamp=first_stamp, last_panel_stamp=last_stamp,
                  max_panel_gap_s=max_stamp_gap,
                  waveform="bounded sinusoids on surge, sway, heave and yaw")
    return state, result


def _check_physics_ready(log, engine, device, graph):
    """Check the actual child process selection before accepting station telemetry."""
    marker = (f"[physics] CUDA ready device=cuda:0 graph={int(graph)}" if device == "cuda"
              else f"[physics] engine={engine} ")
    lines = log.splitlines()
    ready = marker in lines if device == "cuda" else any(line.startswith(marker) for line in lines)
    require(ready, f"Missing physics readiness marker: {marker}")


def _check_device(state, args):
    """Require CUDA metadata while accepting historical CPU-only fixtures."""
    from uuv_mujoco.physics.engines import _use_cuda_graph
    device = getattr(args, "device", "cpu")
    graph = _use_cuda_graph(args.engine, device, getattr(args, "cuda_graph", None))
    require(state.get("device", "cpu") == device, f"Wrong device: {state.get('device')}")
    require(state.get("cuda_graph", False) is graph, f"Wrong CUDA Graph: {state.get('cuda_graph')}")


def test(ws, args, report, clock):
    def read():
        state = json.loads(ws.recv(timeout=3))
        require(state["engine"] == args.engine, f'Wrong engine: {state["engine"]}')
        _check_device(state, args)
        return state

    def wait(predicate, seconds):
        end = monotonic() + seconds
        while monotonic() < end:
            state = read()
            if predicate(state):
                return state
        raise TimeoutError(str((state['status'], state['armed'], state['online'])))

    def send(action, state, **extra):
        ws.send(json.dumps(dict(action=action, stamp=state["stamp"], **extra)))

    def ready(s):
        return s['phase'] == 'Ready' and s['online'] and s['armed'] is False and s['enabled']

    state = wait(lambda s: ready(s) and all(x is not None for x in s['sensor_seq']) and clock, 30)
    start = clock[-1]
    report["start_sensors"] = state["sensor_seq"]
    samples = report["samples"] = []
    if not args.observe:
        send("Manual", state)
        state = wait(lambda s: s["mine"] and s["armed"] and s["phase"] == "Manual", 6)

        def hold(axes, seconds):
            nonlocal state
            stamp = state['stamp']
            initial = state['pwm']
            onset = None
            started = monotonic()
            while state['stamp'] - stamp < seconds:
                require(state["mine"] and state["armed"] and state["phase"] == "Manual", "Control lost")
                send("sticks", state, axes=axes)
                state = read()
                if onset is None and state['pwm'] and state['pwm'] != initial:
                    onset = 1000 * (monotonic() - started)
            return dict(first_panel_pwm_change_ms=onset, duration_s=state['stamp'] - stamp, pwm=state['pwm'],
                        force=state['force'], input_seq=state['input_seq'])

        try:
            neutral = [0., 0., 0., 0.]
            if args.dynamic:
                state, report["dynamic"] = drive_dynamic(state, read, send, args.seconds)
                deadline = monotonic() + 3.
                while monotonic() < deadline:
                    require(state["mine"] and state["armed"] and state["phase"] == "Manual", "Control lost")
                    send("sticks", state, axes=neutral)
                    previous_stamp = state["stamp"]
                    state = read()
                    require(state["stamp"] > previous_stamp, "Panel timestamps are not increasing")
                    if state["pwm"] == [1500] * 6:
                        break
                require(state["pwm"] == [1500] * 6, "Neutral PWM not confirmed")
                report["dynamic"]["neutral_pwm"] = state["pwm"]
            else:
                hold(neutral, .4)
                # T1..T6 sign conventions from docx/validation/stick-check.json.
                for i, (axis, signs) in enumerate(zip(('surge', 'sway', 'up', 'yaw'),
                        ((-1,-1,1,1,0,0), (1,-1,1,-1,0,0), (0,0,0,0,-1,-1), (1,-1,-1,1,0,0)))):
                    for d in (1, -1):
                        axes = neutral.copy()
                        axes[i] = .6 * d
                        held = hold(axes, .75)
                        released = hold(neutral, .35)
                        ok = (held["pwm"] and held["force"] and
                              all((p-1500)*sign*d > 25 and f*sign*d > .25 if sign else p == 1500
                                  for p, f, sign in zip(held["pwm"], held["force"], signs, strict=True))
                              and released["pwm"] == [1500]*6)
                        samples.append(dict(axis=axis, direction=d, held=held, released=released, passed=bool(ok)))
                        print(axis, d, held["pwm"], released["pwm"], bool(ok), flush=True)
        finally:
            if state["mine"]:
                try:
                    if args.dynamic:
                        send("sticks", state, axes=[0., 0., 0., 0.])
                finally:
                    send("Stop", state)
            state = wait(ready, 7)
        report["manual_disarmed"] = state["armed"] is False
    if args.motion:
        send("Test all", state)
        wait(lambda s: s["mine"] and s["armed"], 7)
        state = wait(ready, 75)
        report["motion"] = state["status"]
        print("Motion", state["status"], flush=True)
    while monotonic() - start[0] < args.seconds:
        state = read()
        require(ready(state), "Station stopped or another operator took control")
    report["end_sensors"] = state["sensor_seq"]
    report["end_armed"] = state["armed"]
    require(all(b is not None and b > a for a, b in zip(report["start_sensors"], state["sensor_seq"])),
            "Sensor sequence did not advance")
    return start


def stats(clock, start):
    data = [p for p in clock if p[0] >= start[0]]
    require(len(data) >= 2 and monotonic() - data[-1][0] < .5, "Stale simulation clock")
    gaps = sum(b[2] != a[2]+1 for a, b in zip(data, data[1:]))
    require(all(b[1] > a[1] and b[3] == a[3] for a,b in zip(data, data[1:])), "Time reset")
    def rate(a,b):
        return (b[1] - a[1]) / 500000 / (b[0] - a[0])
    windows, last = [], start
    for p in data:
        if p[0]-last[0] >= 5:
            windows.append(rate(last,p))
            last = p
    hz = rate(start, data[-1])
    return dict(wall_s=data[-1][0]-start[0], sim_s=(data[-1][1]-start[1])*1e-9,
                clock_messages=len(data), sequence_gaps=gaps, rtf=hz/2000,
                estimated_step_hz=hz, complete_5s_estimated_hz=windows,
                windows_below_2000=sum(x < 2000 for x in windows),
                note="Zenoh clock samples at 100 Hz, 0.5 ms scene dt. No per-step deadline inference.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--zenoh-port", type=int, default=7550)
    p.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE)
    p.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    p.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=None)
    p.add_argument("--seconds", type=float, default=15)
    p.add_argument("--motion", action="store_true")
    p.add_argument("--dynamic", action="store_true", help="Run sustained changing manual input")
    p.add_argument("--sensors", action="store_true", help="Audit all native sensor sequences")
    p.add_argument("--observe", action="store_true", help="Skip manual input")
    p.add_argument("--report", type=Path, required=True)
    p.add_argument("--physics-log", type=Path, help="Verify the selected physics child readiness marker")
    args = p.parse_args()
    from uuv_mujoco.physics.engines import _use_cuda_graph
    try:
        args.cuda_graph = _use_cuda_graph(args.engine, args.device, args.cuda_graph)
    except ValueError as exc:
        p.error(str(exc))
    require(sum((args.observe, args.motion, args.dynamic)) <= 1, "Choose observation, motion, or dynamic input")
    require(0 < args.seconds < float("inf"), "Choose a finite positive interval")
    require(0 < args.port < 65536 and 0 < args.zenoh_port < 65536, "Invalid local ports")
    if args.physics_log is not None:
        _check_physics_ready(args.physics_log.read_text(), args.engine, args.device, args.cuda_graph)
    host = f"127.0.0.1:{args.port}"
    origin = "http://" + host
    http = build_opener(ProxyHandler({}))
    with http.open(origin + '/health', timeout=3) as response:
        require(response.read() == b"uuv-sim-station", "Wrong server")
    with http.open(origin + '/', timeout=3) as response:
        page = response.read()
        require(b'/station.js' in page, "Missing station dashboard")
    if b'data-viewer="viser"' in page:
        with http.open(origin + '/scene', timeout=3) as response:
            require(b'<html' in response.read().lower(), "Missing Viser bundle")
    clock = []
    delivery, errors = Delivery(), []

    def capture(sample):
        now = monotonic()
        try:
            name = str(sample.key_expr).removeprefix(PREFIX)
            row = json.loads(sample.payload.to_bytes())
            if name == "clock":
                clock.append((now, row["sim_ns"], row["seq"], row["epoch"]))
            else:
                delivery.record(name, row, attachment=sample.attachment, received_s=now)
        except (ValueError, KeyError, TypeError) as exc:
            if not errors:
                errors.append(str(exc))

    report = dict(engine=args.engine, device=args.device, cuda_graph=args.cuda_graph, source="Station control WebSocket and local Zenoh clock")
    with client(args.zenoh_port) as session, session.declare_subscriber(PREFIX+("*" if args.sensors else "clock"), capture):
        with connect(f"ws://{host}/control", origin=origin, proxy=None, close_timeout=1) as ws:
            start = test(ws, args, report, clock)
        measure = report["timing"] = stats(clock, start)
    report["control_metric"] = "Local send to first changed PWM on the sampled station panel, including UI and telemetry"
    if args.sensors:
        report["sensors"] = delivery.report()
        report["sensor_metric"] = "Modeled simulation delay and separate local monotonic Zenoh put-to-callback delay when attached."
        report["decode_errors"] = errors
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print({k: v for k, v in measure.items() if not isinstance(v, list)}, flush=True)
    require(not errors, f"Malformed delivery: {errors}")
    if args.sensors:
        require(all(row["packets"] >= 2 and row["discontinuities"] == 0 for row in report["sensors"].values()),
                "Missing sensor or discontinuous capture sequence")
    require(measure["sequence_gaps"] == 0, "Clock gaps")
    if not (args.observe or args.dynamic):
        require(len(report["samples"]) == 8 and all(s["passed"] for s in report["samples"]),
                "Stick test failure")
    require(not args.motion or report["motion"] == "10/10 passed", "Motion test failure")


if __name__ == '__main__':
    main()
