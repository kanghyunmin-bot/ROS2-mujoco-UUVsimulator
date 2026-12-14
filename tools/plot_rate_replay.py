"""Plot matched recorded and replayed DFKI pressure depth and body rates.

This reads existing residual CSVs and bag data. It does not run a simulator or
reconstruct unavailable position, velocity or attitude measurements.
"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import html
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "uuv_mujoco/real2sim"))
from onboard_bag import read_trial
from evaluate_bag import G, RHO

TRIALS = ("random", "7m")
HORIZONS = (1, 3, 5, 10)
CHANNELS = ("relative_depth_m", "wx_rad_s", "wy_rad_s", "wz_rad_s")


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def load_report(directory):
    path = directory / "results.json"
    result = json.loads(path.read_text(encoding="utf-8"))
    if result.get("complete") is not True or result.get("fcu_enabled") is not False:
        raise ValueError(f"Expected a complete offline replay in {path}")
    return result


def find_window(report, trial, device):
    matches = [row for row in report["windows"] if row.get("trial") == trial
               and row.get("engine") == "newton-mujoco" and row.get("requested_physics_hz") == 2000]
    if len(matches) != 1:
        raise ValueError(f"Expected one Newton 2000 Hz window for {trial}")
    row = matches[0]
    dt = row.get("actual_timestep_s", row.get("timestep_s"))
    if not isinstance(dt, (int, float)) or not math.isclose(dt, .0005, rel_tol=0, abs_tol=1e-12):
        raise ValueError("Reported timestep is not 2000 Hz")
    if not math.isclose(float(row.get("timestep_s", dt)), dt, rel_tol=0, abs_tol=1e-12):
        raise ValueError("Recorded timestep fields disagree")
    actual = row.get("actual_device", report.get("requested_device"))
    if device == "cuda" and (not isinstance(actual, str) or not actual.startswith("cuda")):
        raise ValueError("CUDA report must identify an actual CUDA device")
    if device == "cpu" and actual is not None and actual != "cpu":
        raise ValueError("CPU report identifies a different device")
    if set(row.get("horizons", {})) != {str(value) for value in HORIZONS}:
        raise ValueError("Expected identical 1, 3, 5 and 10 second horizons")
    return row


def check_sources(report, bags):
    """Match the report's source metadata and bag hashes to files on disk."""
    for trial in TRIALS:
        bag = bags / trial
        source = json.loads((bag / "source.json").read_text(encoding="utf-8"))
        declared = report["sources"][trial]
        if any(declared.get(key) != value for key, value in source.items()) or source.get("trial") != trial:
            raise ValueError(f"Source metadata mismatch for {trial}")
        dbs = sorted(bag.glob("*.db3"))
        if not dbs or [digest(path) for path in dbs] != declared.get("bag_sha256"):
            raise ValueError(f"Bag hash mismatch for {trial}")


def check_reports(cpu, cuda):
    if cuda is None:
        return
    for key in ("profile", "config_sha256", "scene_sha256", "sources", "versions"):
        if cpu.get(key) is None or cpu.get(key) != cuda.get(key):
            raise ValueError(f"CPU and CUDA reports differ in {key}")
    for trial in TRIALS:
        a, b = find_window(cpu, trial, "cpu"), find_window(cuda, trial, "cuda")
        if not math.isclose(float(a["start_s"]), float(b["start_s"]), abs_tol=1e-9, rel_tol=0):
            raise ValueError(f"CPU and CUDA reference windows differ for {trial}")
        if a.get("fcu_enabled") != b.get("fcu_enabled"):
            raise ValueError("CPU and CUDA FCU conditions differ")


def read_residuals(directory, trial):
    folder = directory / trial / "newton-mujoco" / "2000"
    pressure = np.loadtxt(folder / "pressure.csv", delimiter=",", skiprows=1, ndmin=2)
    rates = np.loadtxt(folder / "rates.csv", delimiter=",", skiprows=1, ndmin=2)
    for name, data, columns in (("pressure", pressure, 2), ("rates", rates, 4)):
        if (data.ndim != 2 or data.shape[1] != columns or len(data) < 2 or not np.isfinite(data).all()
                or np.any(np.diff(data[:, 0]) <= 0) or data[0, 0] < 0 or data[-1, 0] < 9.75
                or np.max(np.diff(data[:, 0])) > .25):
            raise ValueError(f"Invalid or incomplete {name} residuals in {folder}")
    return pressure, rates


def reconstruct(streams, start, pressure, rates):
    """Recover modeled channels from modeled-minus-recorded residuals."""
    def interpolate(raw, time, column):
        query = start + time
        if query.min() < raw[0, 0] or query.max() > raw[-1, 0]:
            raise ValueError("Recorded sensor data do not span replay capture times")
        return np.interp(query, raw[:, 0], raw[:, column])
    measured_pressure = interpolate(streams["pressure2"], pressure[:, 0], 1)
    recorded_depth = (measured_pressure - measured_pressure[0]) / (RHO * G)
    modeled_depth = recorded_depth + (pressure[:, 1] - pressure[0, 1]) / (RHO * G)
    values = {"relative_depth_m": {"time_s": pressure[:, 0], "recorded": recorded_depth, "modeled": modeled_depth}}
    for axis, name in enumerate(CHANNELS[1:]):
        recorded = interpolate(streams["attitude"], rates[:, 0], axis + 4)
        values[name] = {"time_s": rates[:, 0], "recorded": recorded,
                        "modeled": recorded + rates[:, axis + 1]}
    return values


def compare_horizons(values, report_window):
    metrics = {}
    for horizon in HORIZONS:
        per = {}
        for name in CHANNELS:
            series = values[name]
            mask = series["time_s"] <= horizon + 1e-8
            if not np.any(mask):
                raise ValueError("Missing requested horizon samples")
            residual = series["modeled"][mask] - series["recorded"][mask]
            per[name] = float(np.sqrt(np.mean(residual * residual)))
        reported = report_window["horizons"][str(horizon)]
        original = [reported["relative_depth_m"]["rmse"][0], *reported["rates_rad_s"]["rmse"]]
        if not np.allclose(list(per.values()), original, atol=1e-8, rtol=1e-6):
            raise ValueError("Residual CSV metrics disagree with the replay report")
        metrics[str(horizon)] = per
    return metrics


def build(cpu_dir, bags, cuda_dir=None):
    cpu = load_report(cpu_dir)
    cuda = load_report(cuda_dir) if cuda_dir else None
    check_sources(cpu, bags)
    if cuda:
        check_sources(cuda, bags)
    check_reports(cpu, cuda)
    rows, metrics, hashes, windows = [], {}, {}, {}
    for trial in TRIALS:
        a = find_window(cpu, trial, "cpu")
        start = float(a["start_s"])
        windows[trial] = {"cpu": {key: a.get(key) for key in
                                 ("start_s", "actual_timestep_s", "actual_device", "actual_cuda_graph", "contact_steps")}}
        streams = read_trial(bags / trial)
        pressure, rates = read_residuals(cpu_dir, trial)
        cpu_values = reconstruct(streams, start, pressure, rates)
        metrics[trial] = {"cpu": compare_horizons(cpu_values, a)}
        hashes[trial] = {"cpu_pressure": digest(cpu_dir / trial / "newton-mujoco/2000/pressure.csv"),
                         "cpu_rates": digest(cpu_dir / trial / "newton-mujoco/2000/rates.csv")}
        gpu_values = None
        if cuda:
            b = find_window(cuda, trial, "cuda")
            windows[trial]["cuda"] = {key: b.get(key) for key in
                                      ("start_s", "actual_timestep_s", "actual_device", "actual_cuda_graph", "contact_steps")}
            p, r = read_residuals(cuda_dir, trial)
            if (pressure.shape != p.shape or rates.shape != r.shape
                    or not np.allclose(pressure[:, 0], p[:, 0], atol=1e-7, rtol=0)
                    or not np.allclose(rates[:, 0], r[:, 0], atol=1e-7, rtol=0)):
                raise ValueError(f"CPU and CUDA sensor capture schedules differ for {trial}")
            gpu_values = reconstruct(streams, start, p, r)
            metrics[trial]["cuda"] = compare_horizons(gpu_values, b)
            hashes[trial].update(cuda_pressure=digest(cuda_dir / trial / "newton-mujoco/2000/pressure.csv"),
                                 cuda_rates=digest(cuda_dir / trial / "newton-mujoco/2000/rates.csv"))
        for name in CHANNELS:
            s = cpu_values[name]
            for i in range(len(s["time_s"])):
                rows.append({"trial": trial, "channel": name, "time_s": float(s["time_s"][i]),
                             "recorded": float(s["recorded"][i]), "cpu": float(s["modeled"][i]),
                             "cuda": None if gpu_values is None else float(gpu_values[name]["modeled"][i])})
    metadata = {"created_utc": datetime.now(timezone.utc).isoformat(), "cpu_report": str((cpu_dir / "results.json").resolve()),
                "cpu_report_sha256": digest(cpu_dir / "results.json"),
                "cuda_report": str((cuda_dir / "results.json").resolve()) if cuda else None,
                "cuda_report_sha256": digest(cuda_dir / "results.json") if cuda else None,
                "bags": str(bags.resolve()), "sources": cpu["sources"], "profile": cpu["profile"],
                "config_sha256": cpu["config_sha256"], "scene_sha256": cpu["scene_sha256"],
                "versions": cpu["versions"],
                "residual_hashes": hashes, "windows": windows, "metrics_rmse": metrics, "horizons_s": list(HORIZONS),
                "notes": ["7m is reused regression data; random is a training recording.",
                          "Residuals are simulated minus recorded; both depth series start at the first pressure sample.",
                          "Pressure converts to depth using 1000 kg/m3 and 9.80665 m/s2.",
                          "Recorded body angular rates use ROS FLU, converted from DFKI FRD.",
                          "Recorded data are interpolated only at sensor capture timestamps, without time warping.",
                          "The historical report has no source revision or complete model-setting digest; matching hashes do not establish full implementation identity.",
                          "No position, linear velocity, attitude or full 6-DOF accuracy is inferred."]}
    return rows, metadata


def _text(x, y, text, size=11, attrs=""):
    return f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" {attrs}>{html.escape(str(text))}</text>'


def write_svg(path, rows, include_cuda):
    width, height = 1200, 920
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="white"/><g font-family="sans-serif" fill="#1a303e">',
           _text(30, 34, "DFKI recorded and simulated motion at 2000 Hz", 21),
           _text(30, 56, "Ten-second open-loop replays. 7m is reused regression data.", 12)]
    colors = {"recorded": "#172c3c", "cpu": "#15768a", "cuda": "#c45432"}
    labels = ["recorded", "cpu"] + (["cuda"] if include_cuda else [])
    names = {"relative_depth_m": "Relative depth (m)", "wx_rad_s": "Roll rate (rad/s)",
             "wy_rad_s": "Pitch rate (rad/s)", "wz_rad_s": "Yaw rate (rad/s)"}
    for col, trial in enumerate(TRIALS):
        x0 = 65 + col * 575
        out.append(_text(x0, 90, f"{trial} {'(reused regression)' if trial == '7m' else '(training)'}", 15,
                         'font-weight="bold"'))
        for row, channel in enumerate(CHANNELS):
            selected = [r for r in rows if r["trial"] == trial and r["channel"] == channel]
            left, right = x0 + 65, x0 + 530
            top, bottom = 110 + row * 185, 250 + row * 185
            vals = [r[key] for r in selected for key in labels if r[key] is not None]
            lo, hi = min(vals), max(vals)
            if lo == hi:
                lo, hi = lo - 1, hi + 1
            margin = (hi - lo) * .08
            lo, hi = lo - margin, hi + margin
            out.append(_text(x0, top - 8, names[channel], 12, 'font-weight="bold"'))
            for tick in range(3):
                t = tick / 2
                y = bottom - t * (bottom - top)
                value = lo + t * (hi - lo)
                out.append(f'<line x1="{left}" y1="{y:.2f}" x2="{right}" y2="{y:.2f}" stroke="#dbe5ea"/>')
                out.append(_text(left - 5, y + 4, f"{value:.3g}", 10, 'text-anchor="end"'))
            for tick in (0, 5, 10):
                x = left + tick / 10 * (right - left)
                out.append(_text(x, bottom + 15, str(tick), 10, 'text-anchor="middle"'))
            for key in labels:
                points = " ".join(f'{left + r["time_s"] / 10 * (right-left):.2f},'
                                  f'{bottom - (r[key]-lo)/(hi-lo)*(bottom-top):.2f}' for r in selected)
                out.append(f'<polyline points="{points}" fill="none" stroke="{colors[key]}" stroke-width="1.5"/>')
    out.append(_text(580, 863, "Sensor capture time since replay start (s)", 12, 'text-anchor="middle"'))
    for index, key in enumerate(labels):
        x = 65 + index * 200
        out.append(f'<line x1="{x}" y1="890" x2="{x+25}" y2="890" stroke="{colors[key]}" stroke-width="3"/>')
        out.append(_text(x + 33, 894, {"recorded": "Recorded", "cpu": "Newton CPU", "cuda": "Newton CUDA"}[key], 12))
    out.append('</g></svg>\n')
    path.write_text("\n".join(out), encoding="utf-8")


def write_results(output, rows, metadata):
    output.mkdir(parents=True, exist_ok=False)
    with (output / "motion.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=("trial", "channel", "time_s", "recorded", "cpu", "cuda"),
                                lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (output / "report.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    write_svg(output / "motion.svg", rows, metadata["cuda_report"] is not None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cpu", type=Path, required=True, help="CPU rate_replay output directory")
    parser.add_argument("--cuda", type=Path, help="Optional CUDA rate_replay output directory")
    parser.add_argument("--bags", type=Path, required=True, help="Original derived DFKI bag directory")
    parser.add_argument("--output", type=Path, required=True, help="Fresh output directory")
    args = parser.parse_args(argv)
    try:
        rows, metadata = build(args.cpu, args.bags, args.cuda)
        metadata["command"] = list(sys.argv[1:] if argv is None else argv)
        write_results(args.output, rows, metadata)
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
