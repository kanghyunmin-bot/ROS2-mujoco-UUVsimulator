"""Audit matched local SITL trials and emit a compact, reproducible table."""
import argparse
import csv
from datetime import datetime
import hashlib
import json
from pathlib import Path
import re
from statistics import median

import numpy as np

from tools.step_report import summarize

ENGINES = ("newton-mujoco", "mujoco")


def read(path):
    return json.loads(path.read_text())


def resource_window(samples, start, duration):
    """Use intervals entirely within the physics timing window."""
    end = start + duration
    intervals = [(b["monotonic_s"] - a["monotonic_s"], b) for a, b in zip(samples, samples[1:])
                 if start <= a["monotonic_s"] < b["monotonic_s"] < end and b["cpu_pct"] is not None]
    if not intervals or any(dt > 3.0 for dt, _ in intervals):
        raise ValueError("Missing process samples or resource sampling stalled")
    coverage = sum(dt for dt, _ in intervals)
    if coverage < .95 * duration:
        raise ValueError("Insufficient resource trace coverage")
    rss = [s["rss_mib"] for _, s in intervals if s["rss_mib"] is not None]
    vram = [s["compute_vram_mib"] for _, s in intervals if s["compute_vram_mib"] is not None]
    return dict(resource_coverage_s=coverage,
                mean_cpu_pct=sum(dt * s["cpu_pct"] for dt, s in intervals) / coverage,
                peak_rss_mib=max(rss, default=None),
                peak_compute_vram_mib=max(vram, default=None),
                vram_samples=len(vram))


def validate_station(station, motion, engine):
    if (station["engine"] != engine or motion["engine"] != engine
            or motion["profile"] != "bluerov2_cfd" or motion["vehicle"] != "bluerov2_standard"):
        raise ValueError("Vehicle, engine or profile mismatch")
    if (station["end_armed"] is not False or station["manual_disarmed"] is not True
            or motion["armed"] is not False or motion["passed"] != 10
            or station["motion"] != "10/10 passed"):
        raise ValueError("Incomplete motion or disarm checks")
    samples = station["samples"]
    expected = {(axis, d) for axis in ("surge", "sway", "up", "yaw") for d in (-1, 1)}
    if (len(samples) != 8 or {(r["axis"], r["direction"]) for r in samples} != expected
            or any(not r["passed"] or r["released"]["pwm"] != [1500]*6 for r in samples)):
        raise ValueError("Missing stick direction or neutral release")
    if (station["decode_errors"] or set(station["sensors"]) != {"imu", "bar30", "dvl", "ping360"}
            or any(row["packets"] < 2 for row in station["sensors"].values())):
        raise ValueError("Missing or unreadable sensor data")


def phase_medians(log):
    """Whole-run medians of the station's rounded five-second phase means."""
    rows = [dict(re.findall(r"(\w+)=([\d.]+)ms", line)) for line in log.splitlines()
            if "[runtime] step stats:" in line]
    keys = ("total", "mj_step", "wrenches", "ros_publish")
    return dict(phase_windows=len(rows), **{
        "phase_"+name+"_ms": median(float(row[name]) for row in rows)
        if rows and all(name in row for row in rows) else None for name in keys
    })


def worst_lateness(path, warmup, seconds):
    """Identify how much delay preceded the worst observed completion."""
    raw = np.memmap(path, dtype="=f8", mode="r", shape=(path.stat().st_size // 32, 4))
    begin = raw[0, 1] + warmup
    lo, hi = np.searchsorted(raw[:, 2], (begin, begin+seconds))
    due, start, finish, dt = raw[lo:hi].T
    late = finish - due - dt
    i = int(np.argmax(late))
    previous = np.flatnonzero(late[:i+1] <= 0.)
    first = int(previous[-1]+1) if len(previous) else 0
    return dict(worst_finish_at_s=float(finish[i]-begin),
                worst_step_start_offset_ms=float(1000*(start[i]-due[i])),
                worst_step_compute_ms=float(1000*(finish[i]-start[i])),
                consecutive_late_through_peak=i-first+1)


def trial(directory, engine, repeat, revision, seconds, *, device='cpu', graph=False):
    d = directory / f"{engine}-{repeat}"
    if not (d/"finish.txt").is_file() or (d/"revision.txt").read_text().strip() != revision:
        raise ValueError(f"Missing finish stamp or mixed revision in {d}")
    motion = read(d/"logs"/f"viser-{engine}.json")
    station = read(d/"station.json")
    validate_station(station, motion, engine)
    log = (d/"station.log").read_text(errors="replace")
    for source in (station, motion):
        if source.get("device", "cpu") != device or source.get("cuda_graph", False) is not graph:
            raise ValueError(f"Device or graph mismatch in {d}")
    if device == "cuda":
        marker = f"[physics] CUDA ready device=cuda:0 graph={int(graph)}"
        observed_graphs = 2 if graph else 0
        if (marker not in log.splitlines() or f"CUDA tick=4 graphs={observed_graphs} " not in log
                or "sensor_mounts=1" not in log):
            raise ValueError(f"Missing evidence for CUDA solver, graph or mounted sensors in {d}")
    trace = d/"steps.bin"
    report = summarize(trace, 5., seconds)
    if report != read(d/"timing.json") or report["dt_s"] != .0005:
        raise ValueError(f"Trace disagrees with stored timing for {d}")
    first = np.fromfile(trace, dtype="=f8", count=4)
    resources = [json.loads(s) for s in (d/"resources.jsonl").read_text().splitlines()]
    window = resource_window(resources, first[1] + 5., seconds)
    n = report["completed"]
    compute = report["compute_ms"]
    watch = station["timing"]
    if watch["wall_s"] < seconds or watch["clock_messages"] < 2:
        raise ValueError(f"Missing or truncated clock observation in {d}")
    observations = [s["held"]["first_panel_pwm_change_ms"] for s in station["samples"]]
    observed = [x for x in observations if x is not None]
    def timestamp(name):
        return datetime.fromisoformat((d/name).read_text().strip())
    result = dict(engine=engine, device=device, cuda_graph=graph, repeat=repeat, revision=revision,
                  wall_s=seconds, completed=n, hz=report["hz"], rtf=report["rtf"],
                  p50_ms=compute["p50"], p95_ms=compute["p95"], p99_ms=compute["p99"],
                  p99_9_ms=compute["p99_9"], max_compute_ms=report["max_compute_ms"],
                  over_budget_pct=100*report["compute_over_budget"]/n,
                  late_finish_pct=100*report["late_finishes"]/n,
                  max_lateness_ms=report["max_lateness_ms"],
                  passes_compute=compute["p99"] <= .5 and report["compute_over_budget"] / n < .01,
                  passes_rtf=.99 <= report["rtf"] <= 1.01, passes_rate=report["hz"] >= 2000.,
                  clock_observation_s=watch["wall_s"], clock_messages=watch["clock_messages"],
                  clock_gaps=watch["sequence_gaps"], observed_stick_changes=len(observed),
                  median_panel_ms=median(observed) if observed else None,
                  launch_to_health_s=(timestamp("health.txt")-timestamp("start.txt")).total_seconds(),
                  **window, **phase_medians(log))
    for k, v in station["sensors"].items():
        for field in ("packets", "discontinuities", "modeled_median_ms", "modeled_max_ms"):
            result[k+"_"+field] = v[field]
        for field in ("transport_samples", "transport_median_ms", "transport_p99_ms"):
            result[k+"_"+field] = v.get(field)
    result.update(worst_lateness(trace, 5., seconds))
    result["trace_sha256"] = hashlib.sha256(trace.read_bytes()).hexdigest()
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--require-targets", action="store_true",
                   help="Write observations, then fail if any paced timing or delivery target was missed")
    p.add_argument("--repeats", type=int, default=3)
    p.add_argument("--seconds", type=int, default=600)
    p.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    p.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=None)
    args = p.parse_args()
    if args.device == "cpu" and args.cuda_graph:
        p.error("Graph replay requires CUDA")
    engines = ENGINES if args.device == "cpu" else ("newton-mujoco",)
    graph = args.device == "cuda" and args.cuda_graph is not False
    if args.repeats < 1 or args.seconds < 60:
        p.error("Need at least one repeat and 60 seconds")
    rev = (args.directory/"revision.txt").read_text().strip()
    if len(rev) != 40 or any(c not in "0123456789abcdef" for c in rev):
        p.error("expected the full committed trial revision")
    records = [trial(args.directory, engine, i, rev, args.seconds, device=args.device, graph=graph)
               for engine in engines for i in range(1, args.repeats+1)]
    args.output.mkdir(exist_ok=False, parents=True)
    with (args.output/"station-trials.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)
    (args.output/"station-trials.json").write_text(json.dumps(records, indent=2, allow_nan=False)+"\n")
    for engine in engines:
        print(engine, {key: median(r[key] for r in records if r["engine"] == engine)
                       for key in ("hz", "rtf", "p50_ms", "p95_ms", "p99_ms", "over_budget_pct",
                                   "late_finish_pct", "mean_cpu_pct", "peak_rss_mib")})

    if args.require_targets and not all(meets_targets(row) for row in records):
        raise SystemExit("One or more runs missed a rate, RTF, computation or delivery target")


def meets_targets(row):
    return (row["passes_rate"] and row["passes_rtf"] and row["passes_compute"] and row["clock_gaps"] == 0
            and all(row[k+"_discontinuities"] == 0 for k in ("imu", "bar30", "dvl", "ping360")))


if __name__ == "__main__":
    main()
