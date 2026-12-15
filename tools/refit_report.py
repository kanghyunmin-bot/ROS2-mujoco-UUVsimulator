"""Verify frozen DFKI replays and export signed residuals and motion summaries."""
import argparse
from html import escape
import json
from pathlib import Path

import numpy as np

from tools import refit_heave as fit
from tools.ut27_results import table

TRIALS = fit.cal.EVALUATION
NAMES = ("Standard", "Previous fit", "Velocity only", "Refit")
COLORS = ("#8293a7", "#c05c29", "#8466b0", "#007e78")
INK = "#142e49"
MUTED = "#496075"


def _stats(values):
    return dict(n=len(values), rmse=float(np.sqrt(np.mean(values**2))), bias=float(values.mean()),
                std=float(values.std()), mae=float(np.abs(values).mean()),
                abs_p95=float(np.percentile(np.abs(values), 95)))


def _read(path, width):
    arr = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if (arr.shape[1] != width or len(arr) < 2 or not np.isfinite(arr).all()
            or np.any(np.diff(arr[:, 0]) <= 0.) or arr[-1, 0] < 9.75 or arr[-1, 0] > 10.00001):
        raise ValueError(f"Incomplete or corrupt sensor residuals in {path}")
    return arr


def _traces(root, rows):
    if (len(rows) != 12 or {(r["trial"], r["index"]) for r in rows}
            != {(t, i) for t in TRIALS for i in range(3)}):
        raise ValueError("Expected all twelve regression windows")
    for row in rows:
        folder = root / row["trial"] / str(row["index"])
        p = _read(folder / "pressure.csv", 2)
        w = _read(folder / "rates.csv", 4)
        a = _read(folder / "attitude.csv", 5)
        if (fit.digest(fit.cal.horizon_metrics(p, w)) != fit.digest(row["horizons"])
                or fit.digest(fit.cal.replay._summary(a[:, 1:])) != fit.digest(row["attitude_rad"])):
            raise ValueError("Stored residuals disagree with reported scores")
        depth = (p[:, 1] - p[0, 1]) / (fit.cal.replay.RHO * fit.cal.replay.G)
        signals = {"relative_depth_m": (p[:, 0], depth), "pressure_pa": (p[:, 0], p[:, 1])}
        for i, axis in enumerate("xyz", 1):
            signals[f"w{axis}_rad_s"] = w[:, 0], w[:, i]
        for i, name in enumerate(("roll", "pitch", "yaw", "geodesic"), 1):
            signals[name + "_rad"] = a[:, 0], a[:, i]
        yield row["trial"], row["index"], signals


def _table(model, traces):
    for trial in ("pooled", *TRIALS):
        subset = [v for t, _, v in traces if t == trial or trial == "pooled"]
        for horizon in (1, 3, 5, 10):
            for key in subset[0]:
                values = np.concatenate([s[key][1][s[key][0] <= horizon + 1.e-8] for s in subset])
                yield dict(model=model, trial=trial, horizon_s=horizon, observable=key, **_stats(values))


def _svg(title, width, height):
    return [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}">',
            f'<title>{escape(title)}</title><rect width="100%" height="100%" fill="#ffffff"/>']


def _text(x, y, label, size=14, color=INK, weight=400, anchor="start"):
    return (f'<text x="{x}" y="{y}" font-family="DejaVu Sans, sans-serif" fill="{color}" '
            f'font-size="{size}" font-weight="{weight}" text-anchor="{anchor}">{escape(str(label))}</text>')


def _line(x1, y1, x2, y2, color="#dce5ea", width=1):
    return f'<path d="M{x1} {y1} L{x2} {y2}" stroke="{color}" stroke-width="{width}"/>'


def _plot(path, by_model, rows):
    svg = _svg("DFKI depth error on previously analyzed recordings", 1140, 526)
    svg += [_text(42, 40, "Depth error on four DFKI recordings", 25, weight=700),
            _text(42, 67, "12 disjoint 10 s windows   /   Newton CPU at 1 ms   /   Reused regression data", 15, MUTED)]
    for i, (name, color) in enumerate(zip(NAMES, COLORS, strict=True)):
        x = 46 + i * 135
        svg += [_line(x, 144, x+15, 144, color, 8), _text(x+23, 149, name, 13)]
    svg += [_text(42, 111, "A   Relative depth RMSE (m)", 17, weight=700),
            _text(619, 111, "B   Refit residual by window (m)", 17, weight=700),
            _line(625, 144, 643, 144, "#8bbab8", 3), _text(650, 149, "Window", 13),
            _line(734, 144, 752, 144, INK, 3), _text(759, 149, "Mean", 13)]
    lookup = {(r["model"], r["horizon_s"]): r["rmse"] for r in rows
              if r["trial"] == "pooled" and r["observable"] == "relative_depth_m"}
    hi = np.ceil(max(lookup.values()) * 1.06 / .2) * .2 or .2
    for i in range(5):
        y = 419 - 59*i
        svg += [_line(92, y, 565, y), _text(82, y+5, f"{hi*i/4:.2f}", 13, MUTED, anchor="end")]
    for j, horizon in enumerate((1, 3, 5, 10)):
        x = 150 + 118*j
        for i, (name, color) in enumerate(zip(NAMES, COLORS, strict=True)):
            h = lookup[name, horizon] * 236 / hi
            svg.append(f'<rect x="{x-43+i*22}" y="{419-h:.2f}" width="18" height="{h:.2f}" fill="{color}"/>')
        svg += [_text(x, 443, f"{horizon} s", 14, anchor="middle"),
                _text(x, 174, f'{lookup["Refit", horizon]:.4f}', 13, COLORS[-1], 700, "middle")]
    series = [v["relative_depth_m"] for _, _, v in by_model["Refit"]]
    t = series[0][0]
    if any(not np.array_equal(s[0], t) for s in series):
        raise ValueError("Cannot pool traces with different sensor clocks")
    values = np.array([s[1] for s in series])
    bound = np.ceil(np.abs(values).max()*5)/5 or .2
    def coord(v):
        return 301 - v*118/bound
    for value in np.linspace(-bound, bound, 5):
        y = coord(value)
        svg += [_line(668, y, 1095, y, "#91a3af" if abs(value)<1e-9 else "#dce5ea"),
                _text(658, y+4, f"{value:.2f}", 13, MUTED, anchor="end")]
    for sec in range(0, 11, 2):
        svg.append(_text(668+42.7*sec, 443, f"{sec} s", 13, anchor="middle"))
    for i, line in enumerate([*values, values.mean(axis=0)]):
        points = " ".join(f"{668+42.7*x:.2f},{coord(y):.2f}" for x, y in zip(t, line, strict=True))
        color, width = (INK, 2.9) if i == len(values) else ("#80b6b2", 1.35)
        svg.append(f'<polyline points="{points}" stroke="{color}" fill="none" stroke-width="{width}"/>')
    svg += [_line(42, 469, 1095, 469),
            _text(42, 498, "Refit values above each group. Residual = simulated minus recorded depth change. Positive means deeper.", 14, MUTED)]
    path.write_text("\n".join(svg + ["</svg>\n"]))


def report(bags, root, output):
    selected = fit.check_freeze(bags, root)
    result = json.loads((root / "newton-mujoco-results.json").read_text())
    if (result["freeze_sha256"] != fit.cal.sha256(root / "freeze.json")
            or result["selected"] != selected or result["engine"] != "newton-mujoco"):
        raise ValueError("Evaluator and frozen selection do not match")
    export_comparison(root, output, result)


def export_comparison(root, output, result):
    """Export the same four CPU comparisons for either frozen search method."""
    models = ("standard", "prior", "prior_seeded", result["selected"])
    rows, traces = [], {}
    baseline = None
    for model, label in zip(models, NAMES, strict=True):
        records = result["regression"]["windows"][model]
        identities = sorted((r["trial"], r["index"], r["start_s"]) for r in records)
        if baseline is not None and identities != baseline:
            raise ValueError("Regression window mismatch")
        baseline = identities
        traces[label] = list(_traces(root / "newton-mujoco-regression" / model, records))
        rows.extend(_table(label, traces[label]))
    output.mkdir(parents=True, exist_ok=False)
    table(output, "motion", rows)
    table(output, "depth-residuals", [
        dict(trial=trial, window=index, time_s=float(t), relative_depth_error_m=float(error))
        for trial, index, signals in traces["Refit"]
        for t, error in zip(*signals["relative_depth_m"], strict=True)
    ])
    _plot(output / "depth.svg", traces, rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("bags", "root", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    report(args.bags, args.root, args.output)
