"""Extract compact paper tables from UT27 simulation evidence without rerunning experiments."""

import argparse
import csv
from hashlib import sha256
from html import escape
import json
import re
from pathlib import Path
from statistics import median

import numpy as np

from tools.vehicle_trial import DT, digest, errors


def read(path):
    return json.loads(path.read_bytes())


def table(output, name, rows):
    """Write the same finite, scalar records as JSON and CSV."""
    if not rows:
        raise ValueError(f"No records for {name}")
    raw = json.dumps(rows, allow_nan=False, indent=2)
    (output / f"{name}.json").write_text(raw + "\n")
    with (output / f"{name}.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def figure(output, name, title, subtitle, labels, panels):
    """Write paired horizontal bar charts with independent zero-based scales."""
    height = 149 + 39 * len(labels)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="{height}" viewBox="0 0 1100 {height}">',
           f'<title>{escape(title)}</title><rect width="100%" height="100%" fill="#fff"/>',
           '<g font-family="DejaVu Sans, sans-serif" fill="#182f43">']

    def text(x, y, label, size=15, weight=400, align="start"):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
                   f'text-anchor="{align}">{escape(str(label))}</text>')

    text(28, 34, title, 22, 700)
    text(28, 60, subtitle, 14)
    for i, label in enumerate(labels):
        text(28, 132 + i * 39, label)
    for x, color, (unit, values) in zip((219, 656), ("#086d78", "#a64c28"), panels, strict=True):
        if len(values) != len(labels) or not np.isfinite(values).all() or min(values) < 0:
            raise ValueError("Chart requires one finite, nonnegative value per label")
        text(x, 94, unit, 15, 700)
        maximum = max(values) or 1
        for i, value in enumerate(values):
            y = 116 + i * 39
            svg.append(f'<rect x="{x}" y="{y}" width="290" height="19" fill="#eef2f4"/>')
            svg.append(f'<rect x="{x}" y="{y}" width="{290 * value / maximum:.3f}" height="19" fill="{color}"/>')
            formatted = f"{value:,.0f}" if value >= 1000 else f"{value:.5g}"
            text(x + 399, y + 16, formatted, align="end")
    (output / f"{name}.svg").write_text("\n".join(svg + ["</g></svg>"]) + "\n")


def trace(directory):
    """Require intact recordings, including the commands used for alignment."""
    meta = read(directory / "metrics.json")
    if digest(directory / "trace.npz") != meta["trace_sha256"] or digest(directory / "commands.csv") != meta["input_sha256"]:
        raise ValueError(f"Changed trace or input in {directory}")
    with np.load(directory / "trace.npz", allow_pickle=False) as source:
        data = {k: source[k] for k in ("state", "external_and_ctrl", "pwm")}
    if meta["dt_s"] != DT or meta["n"] != len(data["state"]) or not all(np.isfinite(a).all() for a in data.values()):
        raise ValueError("Incomplete simulation or invalid time step")
    return meta, data


def matched(a, b):
    for key in ("revision", "profile", "scene_sha256", "profile_sha256", "input_sha256", "scenario", "n",
                "warmup_s", "wiring", "actuator_order", "initial_pose", "initial_twist"):
        if a[0][key] != b[0][key]:
            raise ValueError(f"Unmatched {key}")
    np.testing.assert_array_equal(a[1]["pwm"], b[1]["pwm"])


def parity(folder, output):
    rows = []
    limits = Path(__file__).resolve().parents[1] / "docx/validation/ut27-data/numeric-gates.json"
    for run in ("cycle-60", "rest-3", "decay-3", "partial-3", "entry-3", "floor-3"):
        ref = trace(folder / f"{run}-native")
        for label in ("cpu", "graph"):
            stem = f"{run}-{label}"
            cand = trace(folder / stem)
            matched(ref, cand)
            report = read(folder / f"{stem}.json")
            if (report["thresholds_sha256"] != digest(limits) or report["candidate"] != cand[0]
                    or report["reference"] != ref[0]):
                raise ValueError(f"Stale comparison for {stem}")
            for row in report["horizons"]:
                n = round(row["seconds"] / DT)
                a, b = ref[1]["state"][:n], cand[1]["state"][:n]
                for key, value in errors(a, b).items():
                    if not np.isclose(row[key], value, atol=1e-12, rtol=1e-10):
                        raise ValueError(f"Stored and measured {key} disagree")
                delta = cand[1]["external_and_ctrl"][:n] - ref[1]["external_and_ctrl"][:n]
                def rms(start, stop):
                    return float(np.sqrt(np.square(delta[:, start:stop]).sum() / n))
                rows.append(dict(revision=cand[0]["revision"], scenario=run, candidate=label, **row,
                                 external_force_n=rms(0, 3), external_moment_nm=rms(3, 6), actuator_vector_n=rms(6, 12),
                                 native_contact_ticks=int(np.count_nonzero(a[:, 14])),
                                 candidate_contact_ticks=int(np.count_nonzero(b[:, 14]))))
    table(output, "parity", rows)
    selected = [r for r in rows if r["candidate"] == "graph" and r["scenario"] == "cycle-60"]
    figure(output, "parity", "Trajectory agreement with native MuJoCo",
           "Newton MJWarp with CUDA Graph   /   0.5 ms integration   /   Same six PWM channels   /   Cumulative RMS",
           [f"{r['seconds']} s" for r in selected], [
               ("Position (mm)", [r["position_m"] * 1000 for r in selected]),
               ("Attitude (mrad)", [r["attitude_rad"] * 1000 for r in selected])])


def physics(folder, output):
    rows = []
    runs = [trace(folder / name) for name in ("native", "cpu", "graph", "plain")]
    labels = ["Native CPU", "Newton CPU", "CUDA Graph", "CUDA direct"]
    for label, run, name in zip(labels, runs, ("native", "cpu", "graph", "plain"), strict=True):
        matched(runs[0], run)
        m, data = run
        expected = {"Native CPU": ("mujoco", "cpu", False), "Newton CPU": ("newton-mujoco", "cpu", False),
                    "CUDA Graph": ("newton-mujoco", "cuda:0", True), "CUDA direct": ("newton-mujoco", "cuda:0", False)}
        if (m["engine"], m["device"], m["cuda_graph"]) != expected[label]:
            raise ValueError(f"Wrong device or solver for {label}")
        row = {k: m.get(k) for k in ("created_utc", "revision", "engine", "device", "cuda_graph", "profile",
               "scenario", "dt_s", "n", "warmup_s", "setup_s", "warmup_wall_s", "measured_loop_s",
               "end_to_end_steps_s", "cpu_pct", "peak_process_rss_mib", "input_bytes", "readback_bytes",
               "stream_wait_s", "input_sha256", "trace_sha256")}
        rows.append(dict(label=label, **row, **board(folder / f"{name}-gpu.csv"), **m["measured"], **errors(runs[0][1]["state"], data["state"])))
    table(output, "physics", rows)
    figure(output, "physics", "Single-vehicle physics cost",
           "Standard6   /   Same PWM cycle   /   Unpaced with state readback   /   No sensors, rendering or flight controller",
           labels, [("Recorded loop (steps/s)", [r["end_to_end_steps_s"] for r in rows]),
                    ("Step P99 (ms)", [r["p99_ms"] for r in rows])])


def worlds(folder, output):
    rows, baseline = [], {}
    for path in sorted(folder.glob("w*/result.json"), key=lambda p: ("-g" in p.parent.name, p.parent.name)):
        m = read(path)
        w = m["worlds"]
        with (path.parent / "worlds.csv").open() as stream:
            worlds = list(csv.DictReader(stream))
        if len(worlds) != w or any(int(r["ticks"]) != m["steps"] for r in worlds):
            raise ValueError("Incomplete batch")
        signature = digest(path.parent / "worlds.csv")
        reference = baseline.setdefault(w, (signature, worlds, m))
        if any(m[k] != reference[2][k] for k in ("seed", "steps", "current_spread_mps", "physics_dt_s", "profile", "commit")):
            raise ValueError(f"Unmatched world configuration in {path}")
        maxima = {"position": 0., "velocity": 0., "rpm": 0., "force": 0.}
        for a, b in zip(reference[1], worlds, strict=True):
            for key in a:
                if key in ("x_m", "y_m", "z_m"):
                    group = "position"
                elif key in ("vx_mps", "vy_mps", "vz_mps"):
                    group = "velocity"
                elif key.startswith(("rpm_", "force_")):
                    group = key.split("_")[0]
                elif a[key] != b[key]:
                    raise ValueError(f"Changed world input or counter {key} in {path}")
                else:
                    continue
                error = abs(float(a[key]) - float(b[key]))
                if not np.isfinite(error):
                    raise ValueError("Nonfinite state")
                maxima[group] = max(maxima[group], error)
        row = {k: m[k] for k in ("created_utc", "commit", "profile", "worlds", "steps", "physics_dt_s", "seed",
               "cuda_graph", "graph_steps", "warmup_physics_steps", "startup_s", "wall_s", "cuda_event_ms",
               "aggregate_vehicle_steps_s", "batch_steps_s", "compute_rtf_per_world",
               "warp_mempool_process_high_bytes")}
        rows.append(dict(**row, **board(folder / f"{path.parent.name}-gpu.csv"), final_csv_sha256=signature, identical_to_graph1=signature == reference[0],
                         max_position_component_delta_m=maxima["position"], max_velocity_component_delta_mps=maxima["velocity"],
                         max_rpm_delta=maxima["rpm"], max_force_delta_n=maxima["force"]))
    rows.sort(key=lambda r: (r["worlds"], r["graph_steps"] or 0))
    table(output, "worlds", rows)
    single = [r for r in rows if r["graph_steps"] == 1]
    figure(output, "worlds", "Independent vehicle throughput",
           "One-step CUDA Graph   /   2,000 batch steps   /   Device-resident commands   /   No sensor or policy readback",
           [str(r["worlds"]) for r in single],
           [("Total vehicle steps/s", [r["aggregate_vehicle_steps_s"] for r in single]),
            ("Steps/s per world", [r["batch_steps_s"] for r in single])])


def feedback(folder, output):
    rows = []
    for i in (1, 2, 3):
        result = read(folder / f"replay-{i}/results.json")
        meta = result["input"]
        for solver, values in result["rmse_against_native_proxy"].items():
            trace_path = folder / f"replay-{i}/{solver}.txt"
            if digest(trace_path) != values["sha256"]:
                raise ValueError("External trace changed")
            rows.append(dict(repeat=i, engine=solver, dt_s=meta["dt_s"], steps=meta["steps"],
                             input_sha256=meta["loads_sha256"], **values))
        if set(result["rmse_against_native_proxy"]) != {"stonefish", "gazebo", "isaac"}:
            raise ValueError("Missing feedback engine")
    if len(rows) != 9 or len({r["input_sha256"] for r in rows}) != 1:
        raise ValueError("Expected three identical feedback schedules per engine")
    table(output, "feedback", rows)
    names = ["stonefish", "gazebo", "isaac"]
    def medians(key):
        return [median(r[key] for r in rows if r["engine"] == name) for name in names]
    figure(output, "feedback", "Shared underwater load model",
           "Median RMS difference from a MuJoCo rigid proxy   /   Three 1 s replays   /   No native hydrodynamics or SITL",
           ["Stonefish", "Gazebo", "Isaac PhysX"], [("COM position (m)", medians("com_position_m")),
                                                     ("Attitude (rad)", medians("attitude_rad"))])


def board(path):
    """Summarize whole-board samples across the entire process lifetime."""
    with path.open() as stream:
        rows = list(csv.reader(stream))[1:]
    gpu = [float(row[1].split()[0]) for row in rows]
    used = [float(row[2].split()[0]) for row in rows]
    return dict(board_samples=len(gpu), board_mean_utilization_pct=sum(gpu) / len(gpu) if gpu else None,
                board_peak_used_mib=max(used, default=None))


def platform_summary(folder, output):
    """Separate observer and process scopes from solver-loop durations."""
    rows = []
    for i in (1, 2, 3):
        for mode in ("prepare", "stonefish", "gazebo", "isaac", "render"):
            if mode == "render":
                root = folder / f"isaac-render-{i}"
                log, time_file, gpu_file = root / "run.log", root / "time.txt", root / "gpu.csv"
                frame = read(root / "rgb/frames.json")
                if (frame["frame_count"] != 20 or frame["physics_steps"] != 2000
                        or digest(root / "isaac-render.txt") != digest(folder / f"external/replay-{i}/isaac.txt")):
                    raise ValueError("Unpaired rendered states or incomplete frame export")
            else:
                root = folder / "external"
                log, time_file, gpu_file = (root / f"{mode}-{i}{suffix}" for suffix in (".log", "-time.txt", "-gpu.csv"))
            match = re.search(r"2000 steps in ([.0-9eE+-]+) s", log.read_text(errors="replace"))
            if not match:
                raise ValueError(f"Missing loop time in {log}")
            timing = time_file.read_text()
            def extract(key):
                return next(line.rsplit(": ", 1)[1] for line in timing.splitlines() if key in line)
            elapsed = sum(float(part) * 60**index for index, part in
                          enumerate(reversed(extract("Elapsed (wall clock)").split(":"))))
            rows.append(dict(mode=mode, repeat=i, loop_s=float(match[1]), command_wall_s=elapsed,
                             command_cpu_pct=float(extract("Percent of CPU").rstrip("%")),
                             command_max_rss_mib=int(extract("Maximum resident set size")) / 1024,
                             **board(gpu_file)))
    table(output, "platform-scope", rows)


def passive(folder, output):
    rows = []
    for i in (1, 2, 3):
        stem = f"plain-observation-{i}"
        d = folder / stem
        report = read(d / "observation.json")
        if (not report["complete"] or report["closed_loop_motion"] != "unavailable" or report["commands_sent"]
                or report["cuda_graph"] or report["timing"]["wall_s"] != 600):
            raise ValueError(f"Unexpected or incomplete observation in {d}")
        timing, telemetry = report["timing"], report["telemetry"]
        streams = telemetry["streams"]
        row = {k: timing[k] for k in ("wall_s", "sim_s", "hz", "rtf", "completed", "max_compute_ms",
               "compute_over_budget", "late_finishes", "max_lateness_ms", "original_timeline_end_lag_s",
               "discarded_schedule_lag_s", "schedule_reset_count")}
        for sensor in ("clock", "bar30", "imu", "dvl", "ping360"):
            for field in ("packets", "wall_rate_hz", "max_wall_gap_s", "sequence_discontinuities"):
                row[f"{sensor}_{field}"] = streams[sensor][field]
        log = (d / "station.log").read_text(errors="replace")
        rows.append(dict(repeat=i, revision=report["revision"], commands_sent=0, motion="unavailable",
                         heartbeat_expirations=log.count("Heartbeats from system 1 timed out"),
                         **row, **{k+"_ms": v for k, v in timing["compute_ms"].items()},
                         **telemetry["panel"], observer_errors=telemetry["observer_errors"],
                         **report["resources"], **board(folder / f"{stem}-gpu.csv")))
    table(output, "passive", rows)


def graph_audit(folder, output):
    rows = []
    for entry in read(folder / "report/station-trials.json"):
        stem = "newton-mujoco-" + str(entry["repeat"])
        station = folder / stem
        if (entry["device"] != "cuda" or not entry["cuda_graph"]
                or entry["trace_sha256"] != digest(station / "steps.bin")):
            raise ValueError(f"Changed CUDA station evidence for {stem}")
        reports = re.findall(r"CUDA tick=(\d+) graphs=2 command_bytes=(\d+) mirror_bytes=(\d+) stream_wait_s=([\d.]+)",
                             (station / "station.log").read_text(errors="replace"))
        tick, commands, mirror, wait = reports[-1]
        if int(tick) < entry["completed"] or int(mirror) != int(tick) * 236:
            raise ValueError("Incomplete mirror evidence")
        rows.append(dict(**entry, logged_ticks=int(tick), command_bytes=int(commands),
                         mirror_bytes=int(mirror), stream_wait_s=float(wait),
                         mean_stream_wait_us=1e6 * float(wait) / int(tick),
                         **board(folder / f"{stem}-gpu.csv")))
    table(output, "graph-station", rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Stage 4 evidence directory")
    parser.add_argument("output", type=Path, help="Fresh directory for compact results")
    parser.add_argument("--station", action="store_true", help="Include the archived Graph station and passive trials")
    parser.add_argument("--resources", action="store_true", help="Include three paired Isaac RGB captures and process logs")
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    for method, name in ((parity, "parity-final"), (physics, "physics"), (worlds, "worlds"), (feedback, "external")):
        method(args.root / name, args.output)
    if args.station:
        passive(args.root, args.output)
        graph_audit(args.root / "graph1", args.output)
    if args.resources:
        platform_summary(args.root, args.output)
    manifest = {p.name: sha256(p.read_bytes()).hexdigest() for p in sorted(args.output.iterdir())}
    (args.output / "sha256.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    main()
