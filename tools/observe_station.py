"""Record an unattended, unarmed station without sending control messages."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import struct
import sys
import threading
import time
from urllib.request import ProxyHandler, build_opener


PREFIX = "uuv/bluerov2/"
MARKER = "[physics] CUDA ready device=cuda:0 graph=0"


def alive(pid):
    """Treat zombies as dead without signaling any process."""
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return fields[0] != "Z"
    except (FileNotFoundError, ProcessLookupError):
        return False


def trace_bounds(path):
    """Read only complete persisted trace records."""
    try:
        with path.open("rb") as stream:
            size = os.fstat(stream.fileno()).st_size // 32 * 32
            if not size:
                return None
            first = struct.unpack("=4d", stream.read(32))
            stream.seek(size - 32)
            last = struct.unpack("=4d", stream.read(32))
            return first, last, size // 32
    except FileNotFoundError:
        return None


def panel_coverage(rows, begin, end, stale_s=.5):
    """Bound last-observation coverage rather than carrying stale state forward."""
    coverage = dict(online_s=0., offline_s=0., armed_false_s=0., armed_true_s=0., armed_unknown_s=0.)
    ordered = sorted(rows, key=lambda row: row[0])
    known = 0.
    for index, (stamp, packet) in enumerate(ordered):
        following = ordered[index + 1][0] if index + 1 < len(ordered) else end
        span = max(0., min(end, following, stamp + stale_s) - max(begin, stamp))
        if not span:
            continue
        known += span
        coverage["online_s" if packet.get("online") is True else "offline_s"] += span
        armed = packet.get("armed")
        key = "armed_false_s" if armed is False else "armed_true_s" if armed is True else "armed_unknown_s"
        coverage[key] += span
    coverage["unobserved_or_stale_s"] = max(0., end - begin - known)
    coverage["online_fraction"] = coverage["online_s"] / (end - begin)
    return coverage


class Recorder:
    """Keep raw received packets and compact timing indexes in a fresh directory."""

    def __init__(self, directory):
        self.directory = directory
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.panels = []
        self.streams = {}
        self.errors = []
        self.unexpected_armed = False
        self.raw = (directory / "observations.jsonl").open("x", buffering=1)
        self.error_file = (directory / "observer-events.jsonl").open("x", buffering=1)

    def error(self, source, error):
        with self.lock:
            self.errors.append(dict(monotonic_s=time.monotonic(), source=source, error=str(error)))
            self.error_file.write(json.dumps(self.errors[-1], allow_nan=False) + "\n")

    def record(self, source, packet, attachment=None):
        now = time.monotonic()
        raw = dict(monotonic_s=now, source=source, packet=packet)
        if attachment is not None:
            raw["attachment_hex"] = attachment.hex()
        with self.lock:
            self.raw.write(json.dumps(raw, separators=(",", ":"), allow_nan=False) + "\n")
            if source in ("panel", "vehicle") and packet.get("armed") is True:
                self.unexpected_armed = True
            if source == "panel":
                self.panels.append((now, {k: packet.get(k) for k in
                                         ("online", "armed", "phase", "engine", "device", "cuda_graph")}))
            else:
                self.streams.setdefault(source, []).append((now, packet.get("seq"),
                    packet.get("capture_s"), packet.get("sim_ns"), packet.get("connected"), packet.get("armed")))

    def websocket(self):
        from websockets.sync.client import connect
        while not self.stop.is_set():
            try:
                with connect("ws://127.0.0.1:8765/control", origin="http://127.0.0.1:8765",
                             proxy=None, open_timeout=2., close_timeout=1., max_size=1048576) as ws:
                    while not self.stop.is_set():
                        try:
                            self.record("panel", json.loads(ws.recv(timeout=.25)))
                        except TimeoutError:
                            continue
            except Exception as exc:
                self.error("panel", exc)
                self.stop.wait(1.)

    def zenoh(self):
        import zenoh
        config = zenoh.Config()
        config.insert_json5("mode", '"client"')
        config.insert_json5("connect/endpoints", '["tcp/127.0.0.1:7550"]')
        config.insert_json5("scouting/multicast/enabled", "false")

        def receive(sample):
            try:
                packet = json.loads(sample.payload.to_bytes())
                attachment = sample.attachment.to_bytes() if sample.attachment is not None else None
                self.record(str(sample.key_expr).removeprefix(PREFIX), packet, attachment)
            except Exception as exc:
                self.error("zenoh-packet", exc)

        while not self.stop.is_set():
            try:
                with zenoh.open(config) as session, session.declare_subscriber(PREFIX + "*", receive):
                    self.stop.wait()
            except Exception as exc:
                self.error("zenoh", exc)
                self.stop.wait(1.)

    def start(self):
        def guarded(worker):
            try:
                worker()
            except Exception as exc:
                self.error("observer-worker", exc)
        self.workers = [threading.Thread(target=guarded, args=(self.websocket,), daemon=True),
                        threading.Thread(target=guarded, args=(self.zenoh,), daemon=True)]
        for worker in self.workers:
            worker.start()

    def finish(self):
        self.stop.set()
        for worker in self.workers:
            worker.join(timeout=3.)
        # A blocked Zenoh connection may still own the daemon thread. Keep its
        # files open until process exit and disclose that bounded shutdown.
        return [worker.name for worker in self.workers if worker.is_alive()]

    def report(self, begin, end):
        with self.lock:
            panels = list(self.panels)
            streams = {name: list(rows) for name, rows in self.streams.items()}
            errors = len(self.errors)
        result = {"panel": panel_coverage(panels, begin, end), "streams": {}, "observer_errors": errors}
        for name, all_rows in streams.items():
            rows = [row for row in all_rows if begin <= row[0] < end]
            arrivals = [row[0] for row in rows]
            gaps = [b - a for a, b in zip(arrivals, arrivals[1:])]
            gaps += [arrivals[0] - begin, end - arrivals[-1]] if arrivals else [end - begin]
            seq = [row[1] for row in rows]
            result["streams"][name] = dict(packets=len(rows), wall_rate_hz=len(rows) / (end - begin),
                max_wall_gap_s=max(gaps), sequence_discontinuities=sum(
                    type(a) is not int or type(b) is not int or b != a + 1 for a, b in zip(seq, seq[1:])))
        return result


def trace_report(directory, warmup, seconds):
    """Keep reset-schedule lateness and original 2 kHz timeline lag distinct."""
    import numpy as np
    sys.path.insert(0, str(directory))
    from tools.step_report import summarize
    path = directory / "steps.bin"
    report = summarize(path, warmup, seconds)
    raw = np.memmap(path, dtype="=f8", mode="r", shape=(path.stat().st_size // 32, 4))
    begin = raw[0, 1] + warmup
    low, high = np.searchsorted(raw[:, 2], (begin, begin + seconds))
    due, started, finished, dt = raw[low:high].T
    ordinal = np.arange(low, high)
    original_lag = finished - (raw[0, 0] + (ordinal + 1) * dt)
    schedule_jumps = np.maximum(np.diff(raw[:high, 0]) - raw[0, 3], 0.)
    report.update(original_timeline_end_lag_s=float(original_lag[-1]),
        original_timeline_max_lag_s=float(original_lag.max()),
        discarded_schedule_lag_s=float(schedule_jumps.sum()),
        schedule_reset_count=int(np.sum(schedule_jumps > raw[0, 3] * .5)),
        note="Scheduled deadlines can reset after catch-up limits. No integrated steps are inferred from discarded deadlines.")
    return report


def resource_report(path, begin, end):
    """Summarize valid process-tree samples and disclose observation coverage."""
    samples = [json.loads(line) for line in path.read_text().splitlines()]
    intervals = [(b["monotonic_s"] - a["monotonic_s"], b) for a, b in zip(samples, samples[1:])
                 if begin <= a["monotonic_s"] < b["monotonic_s"] <= end]
    valid = [(dt, row) for dt, row in intervals if dt <= 3. and row.get("cpu_pct") is not None]
    coverage = sum(dt for dt, _ in valid)
    within = [row for row in samples if begin <= row["monotonic_s"] <= end]
    return dict(covered_wall_s=coverage, coverage_fraction=coverage / (end - begin),
                mean_cpu_pct=sum(dt * row["cpu_pct"] for dt, row in valid) / coverage if coverage else None,
                peak_rss_mib=max((row["rss_mib"] for row in within if row.get("rss_mib") is not None), default=None),
                peak_compute_vram_mib=max((row["compute_vram_mib"] for row in within
                                           if row.get("compute_vram_mib") is not None), default=None),
                scope="Managed station process tree. Observer CPU and I/O are outside this tree.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--pid", type=int, required=True)
    parser.add_argument("--seconds", type=float, default=600.)
    parser.add_argument("--warmup", type=float, default=5.)
    parser.add_argument("--startup-timeout", type=float, default=150.)
    args = parser.parse_args()
    if not all(math.isfinite(v) for v in (args.seconds, args.warmup, args.startup_timeout)) or args.seconds <= 0 or args.warmup < 0 or args.startup_timeout <= 0:
        parser.error("Choose positive finite durations and nonnegative warmup")
    directory = args.directory.resolve()
    recorder = Recorder(directory)
    recorder.start()
    result = dict(protocol="unattended disarmed station observation", closed_loop_motion="unavailable",
        commands_sent=0, engine="newton-mujoco", device="cuda:0", cuda_graph=False,
        profile="bluerov2_cfd", revision=(directory / "revision.txt").read_text().strip(),
        created_utc=datetime.now(timezone.utc).isoformat(), requested_wall_s=args.seconds,
        warmup_s=args.warmup, complete=False,
        limitations=["No manual or automatic movement is requested.",
                     "Unknown armed state remains unknown. A disarmed vehicle is not inferred from missing telemetry.",
                     "Observation completion does not satisfy full closed-loop motion or real-time targets.",
                     "Raw packet recording adds observer CPU and disk work outside the sampled station process tree.",
                     "The Viser server is active. No browser connects to the 3D renderer."])
    begin = end = None
    started = time.monotonic()
    http = build_opener(ProxyHandler({}))
    try:
        marker = healthy = False
        trace_count = 0
        trace_progress_at = started
        while True:
            if recorder.unexpected_armed:
                raise RuntimeError("Unexpected armed telemetry during passive observation; stopping the local owner")
            if not alive(args.pid):
                raise RuntimeError("Managed Viser process exited before the observation completed")
            now = time.monotonic()
            if not marker:
                log = (directory / "station.log").read_text(errors="replace")
                marker = MARKER in log.splitlines()
                if "[physics] CUDA ready" in log and not marker:
                    raise RuntimeError("Physics readiness marker does not match CUDA graph=0")
            if marker and not healthy:
                try:
                    with http.open("http://127.0.0.1:8765/health", timeout=.3) as response:
                        healthy = response.read() == b"uuv-sim-station"
                except (OSError, TimeoutError):
                    pass
            bounds = trace_bounds(directory / "steps.bin")
            if bounds and bounds[2] > trace_count:
                trace_count = bounds[2]
                trace_progress_at = now
            if bounds and now - trace_progress_at > 30.:
                raise RuntimeError("Persisted physics trace has not advanced for 30 wall seconds")
            if bounds and begin is None:
                begin = bounds[0][1] + args.warmup
                end = begin + args.seconds
                result.update(window_begin_monotonic_s=begin, window_end_monotonic_s=end)
            if not (marker and healthy and bounds) and now - started > args.startup_timeout:
                raise RuntimeError("Station health or CUDA graph=0 readiness was not observed before startup timeout")
            if marker and healthy and bounds and bounds[1][2] >= end:
                break
            if end is not None and now > end + 30.:
                raise RuntimeError("Persisted physics trace stopped advancing before the complete window")
            time.sleep(.1)
        result["timing"] = trace_report(directory, args.warmup, args.seconds)
        result["complete"] = True
        result["station_health_observed"] = healthy
        result["physics_marker_observed"] = marker
    except Exception as exc:
        result["failure"] = str(exc)
        recorder.error("observation", exc)
    finally:
        result["observer_threads_still_exiting"] = recorder.finish()
        if begin is not None and time.monotonic() > begin:
            actual_end = min(end, time.monotonic())
            result["telemetry"] = recorder.report(begin, actual_end)
            result["telemetry_wall_s"] = actual_end - begin
            try:
                result["resources"] = resource_report(directory / "resources.jsonl", begin, actual_end)
            except (OSError, ValueError, KeyError) as exc:
                result["resource_summary_error"] = str(exc)
        result["finished_utc"] = datetime.now(timezone.utc).isoformat()
        (directory / "observation.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({key: result.get(key) for key in ("protocol", "complete", "closed_loop_motion", "failure")}))
    return 0 if result["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
