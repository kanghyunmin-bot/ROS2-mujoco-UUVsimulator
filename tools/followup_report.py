"""Audit the UT27 follow-up stations, synthetic inertia and independent worlds."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from statistics import median

import numpy as np

from tools.station_trial_report import meets_targets, resource_window
from tools.step_report import summarize
from tools.ut27_results import read, table, trace, matched
from tools.vehicle_trial import digest, errors

MODES = (("Native CPU", "mujoco", "cpu"), ("Newton CPU", "newton-mujoco", "cpu"),
         ("CUDA Graph", "newton-mujoco", "cuda"))
SENSORS = ("imu", "bar30", "dvl", "ping360")


def _dynamic(root, name, engine, device):
    directory = root / ("graph-1" if device == "cuda" else engine + "-1")
    station = read(directory / "station.json")
    timing = read(directory / "timing.json")
    path = directory / "steps.bin"
    first_start = np.fromfile(path, dtype="=f8", count=4)[1]
    start = station["dynamic"]["start_monotonic_s"]
    if (station["engine"] != engine or station["device"] != device or station["cuda_graph"] != (device == "cuda")
            or station["end_armed"] or not station["manual_disarmed"] or station["decode_errors"]
            or station["dynamic"]["elapsed_s"] < 60 or station["dynamic"]["pwm_changes"] < 1
            or set(station["sensors"]) != set(SENSORS) or not (directory / "finish.txt").is_file()
            or summarize(path, start-first_start, 60.) != timing or timing["dt_s"] != .0005):
        raise ValueError(f"Unverified dynamic station {directory}")
    resources = [json.loads(line) for line in (directory / "resources.jsonl").read_text().splitlines()]
    cost = timing["compute_ms"]
    n = timing["completed"]
    return dict(series=root.name, name=name, revision=(directory / "revision.txt").read_text().strip(),
                completed=n, hz=timing["hz"], rtf=timing["rtf"], p50_ms=cost["p50"], p99_ms=cost["p99"],
                p99_9_ms=cost["p99_9"], over_budget_pct=100*timing["compute_over_budget"]/n,
                late_finish_pct=100*timing["late_finishes"]/n, max_lateness_ms=timing["max_lateness_ms"],
                clock_gaps=station["timing"]["sequence_gaps"], pwm_changes=station["dynamic"]["pwm_changes"],
                sensor_gaps=sum(r["discontinuities"] for r in station["sensors"].values()),
                trace_sha256=digest(path), **resource_window(resources, start, 60.))


def _station_summary(paths):
    seen = set()
    for cohort, cpu, gpu in paths:
        for label, engine, device in MODES:
            folder = cpu if device == "cpu" else gpu
            data = read(folder / "report/station-trials.json")
            rows = [r for r in data if r["engine"] == engine]
            if (len(rows) != 3 or {r["repeat"] for r in rows} != {1, 2, 3}
                    or len({r["revision"] for r in rows}) != 1):
                raise ValueError("Require three repeats at one revision per configuration")
            for r in rows:
                if (r.get("device", "cpu") != device or r.get("cuda_graph", False) != (device == "cuda")
                        or r["wall_s"] != 600 or r["trace_sha256"] in seen):
                    raise ValueError("Duplicate trace or wrong device, duration or graph")
                seen.add(r["trace_sha256"])
            yield dict(series=cohort, name=label, revision=rows[0]["revision"], n=3,
                       steps=sum(r["completed"] for r in rows),
                       passes=sum(meets_targets(r) for r in rows), rate_passes=sum(r["passes_rate"] for r in rows),
                       gaps=sum(r["clock_gaps"]+sum(r[f"{s}_discontinuities"] for s in SENSORS) for r in rows),
                       **{key: median(r[key] for r in rows) for key in (
                           "hz", "rtf", "p50_ms", "p95_ms", "p99_ms", "p99_9_ms", "over_budget_pct",
                           "late_finish_pct", "mean_cpu_pct", "peak_rss_mib")},
                       maximum_lateness_ms=max(r["max_lateness_ms"] for r in rows))


def _phase_costs(cpu, gpu):
    """Attribute misses by trace index modulo five, independent of start lateness."""
    for name, engine, device in MODES:
        folder = cpu if device == "cpu" else gpu
        rows = [r for r in read(folder / "report/station-trials.json") if r["engine"] == engine]
        for row in rows:
            path = folder / f"{engine}-{row['repeat']}/steps.bin"
            if digest(path) != row["trace_sha256"]:
                raise ValueError("The station trace changed")
            data = np.memmap(path, dtype="=f8", mode="r", shape=(path.stat().st_size // 32, 4))
            start = data[0, 1] + 5.
            lo, hi = np.searchsorted(data[:, 2], [start, start + 600.])
            if hi - lo != row["completed"] or not np.all(data[lo:hi, 3] == .0005):
                raise ValueError("Different acquisition interval")
            for phase in range(5):
                due, began, ended, dt = data[lo+(phase-lo)%5:hi:5].T
                cost = ended - began
                yield dict(name=name, repeat=row["repeat"], phase=phase, n=len(dt),
                           compute_over=int(np.count_nonzero(cost > dt)),
                           late_finish=int(np.count_nonzero(ended - due > dt)),
                           started_over_one_tick_late=int(np.count_nonzero(began - due >= dt)),
                           p99_ms=float(np.percentile(cost, 99)*1000))


def _latency_plot(path, records):
    from tools.refit_report import _svg, _line, _text, MUTED, INK

    svg = _svg("Closed-loop computation budget", 1140, 384)
    svg += [_text(39, 40, "Closed-loop computation budget", 24, weight=700),
            _text(39, 67, "ArduSub SITL, Zenoh and Viser   /   Median of three 600 s runs per configuration", 15, MUTED)]
    for i, (label, color) in enumerate((("Previous", "#9facbd"), ("Current", "#007e78"))):
        x = 845 + i*124
        svg += [_line(x, 38, x+16, 38, color, 9), _text(x+24, 43, label, 14)]
    for i, (label, _, _) in enumerate(MODES):
        svg.append(_text(39, 161+75*i, label, 16, INK, 700))
    for x, key, title, limit in [(202, "p99_ms", "P99 step time (ms)", .5),
                                 (675, "over_budget_pct", "Steps over 0.5 ms (%)", 1.)]:
        svg.append(_text(x, 107, title, 16, weight=700))
        scale = 316/max(limit, max(r[key] for r in records))
        for index, (name, _, _) in enumerate(MODES):
            for j, (series, color) in enumerate((("Previous", "#9facbd"), ("Current", "#007e78"))):
                row, = [r for r in records if r["series"] == series and r["name"] == name]
                y = 135 + index*75 + j*23
                value = row[key]
                svg += [_line(x, y+7, x+316, y+7, "#f0f4f6", 15),
                        _line(x, y+7, x+value*scale, y+7, color, 15),
                        _text(x+392, y+12, f"{value:.3f}" if limit < 1 else f"{value:.2f}%",
                              14, INK, 700 if j else 400, "end")]
        pos = x + scale*limit
        svg.append(f'<path d="M{pos} 122 V331" stroke="#b64031" stroke-width="2" stroke-dasharray="5 4"/>')
    svg += [_line(39, 357, 65, 357, "#b64031", 2),
            _text(75, 362, "Limits shown in red. P99 at most 0.5 ms and fewer than 1% of steps over budget.", 14, MUTED)]
    path.write_text("\n".join(svg + ["</svg>\n"]))


def _inertia(folder):
    reference = trace(folder / "native")
    expected = [.3, .2, .4, .001, .002, .001]
    if reference[0]["added_mass_diag"] != expected or reference[0]["n"] != 120000:
        raise ValueError("Expected the 60 s synthetic experiment")
    for backend in ("cpu", "graph"):
        candidate = trace(folder / backend)
        matched(reference, candidate)
        meta = candidate[0]
        if (meta["added_mass_diag"] != expected or meta["cuda_graph"] != (backend == "graph")
                or (backend == "graph" and not meta["device"].startswith("cuda"))):
            raise ValueError("Inertia or device mismatch")
        for horizon in (1, 3, 5, 10, 60):
            x, y = (pair[1]["state"][:horizon*2000] for pair in (reference, candidate))
            yield dict(reference="mujoco", candidate=backend, revision=meta["revision"], seconds=horizon,
                       contact_reference=int(np.count_nonzero(x[:, 14])), contact_candidate=int(np.count_nonzero(y[:, 14])),
                       **errors(x, y))


def _worlds(folder):
    for n in (1, 8, 32):
        cpu, gpu = (read(folder / f"{mode}-{n}/result.json") for mode in ("cpu", "gpu"))
        rows = cpu["endpoint_comparison"]
        if (len(rows) != n or cpu["commit"] != gpu["commit"] or gpu["worlds"] != n or cpu["worlds"] != n
                or gpu["steps"] != cpu["steps"] or gpu["current_spread_mps"] != cpu["current_spread_mps"]
                or not gpu["cuda_graph"] or gpu["reset_world"] is not None):
            raise ValueError("Incompatible independent-world reports")
        for row in rows:
            if row["attitude_geodesic_error_rad"] is None or row["angular_velocity_error_rad_s"] is None:
                raise ValueError("Missing attitude or angular rate")
            yield dict(worlds=n, steps=gpu["steps"], revision=gpu["commit"],
                       current_spread_mps=cpu["current_spread_mps"], cpu_steps_s=cpu["aggregate_vehicle_steps_s"],
                       gpu_steps_s=gpu["aggregate_vehicle_steps_s"], **row)


def _transfers(root):
    from tools.readback_ablation import validate
    result = read(root / "results.json")
    if [r["slots"] for r in result["trials"]] != [1, 2, 2, 1, 1, 2]:
        raise ValueError("Incomplete readback comparison")
    for i, row in enumerate(result["trials"]):
        with np.load(root / f"trial-{i}.npz", allow_pickle=False) as data:
            checksum = validate(data["samples"], row["warmup"])
            if (len(data["samples"]) != row["steps"] or row["sha256"] != checksum
                    or checksum != result["trials"][0]["sha256"]):
                raise ValueError("Readback mismatch")
        yield dict(index=i, revision=result["commit"], **row)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("prior_cpu", "prior_gpu", "current_cpu", "current_gpu", "extended", "readback", "output"):
        cli.add_argument(name, type=Path)
    cli.add_argument("--dynamic", nargs="+", type=Path, required=True)
    a = cli.parse_args()
    rows = list(_station_summary([("Previous", a.prior_cpu, a.prior_gpu),
                                  ("Current", a.current_cpu, a.current_gpu)]))
    dynamic = [_dynamic(root, *mode) for root in a.dynamic for mode in MODES]
    acquisitions = list(_inertia(a.extended)), list(_worlds(a.extended)), list(_transfers(a.readback))
    a.output.mkdir(parents=True, exist_ok=False)
    for name, data in zip(("inertia", "endpoints", "readback"), acquisitions, strict=True):
        table(a.output, name, data)
    table(a.output, "stations", rows)
    table(a.output, "phases", list(_phase_costs(a.current_cpu, a.current_gpu)))
    table(a.output, "dynamic", dynamic)
    _latency_plot(a.output / "latency.svg", rows)


if __name__ == "__main__":
    main()
