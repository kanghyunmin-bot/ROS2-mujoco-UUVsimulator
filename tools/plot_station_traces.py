"""Plot audited station-trials.json records without pooling unlike scenarios.

Each --group is LABEL=SCENARIO=PATH. SCENARIO is a user-supplied acquisition
condition such as idle-tail or dynamic. All inputs in a chart must share it.
The SVG writer uses the standard library and does not load trace binaries.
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
from statistics import median
import sys


METRICS = {
    "p50_ms": "P50", "p95_ms": "P95", "p99_ms": "P99", "p99_9_ms": "P99.9",
    "max_compute_ms": "Maximum", "over_budget_pct": "Over budget (%)",
    "late_finish_pct": "Finished late (%)", "mean_cpu_pct": "Mean CPU (%)",
    "peak_rss_mib": "Peak RSS (MiB)", "peak_compute_vram_mib": "Peak compute VRAM (MiB)",
    "resource_coverage_pct": "Resource coverage (%)",
    "worst_step_start_offset_ms": "Start offset (ms)", "worst_step_compute_ms": "Compute time (ms)",
}
COLORS = ("#126174", "#bc492d", "#6353a0", "#4d7d35", "#b97b18", "#3d618c")


def _number(value, name, *, allow_none=True):
    if value is None and allow_none:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite or null")
    return float(value)


def load_groups(specifications):
    """Read explicitly labeled audited reports, retaining one row per trial."""
    rows, sources, scenarios, seen = [], [], set(), set()
    label_identity = {}
    for specification in specifications:
        try:
            label, scenario, filename = specification.split("=", 2)
        except ValueError as exc:
            raise ValueError("--group requires LABEL=SCENARIO=PATH") from exc
        if not label.strip() or not scenario.strip() or not filename:
            raise ValueError("group label, scenario and path must be nonempty")
        path = Path(filename).expanduser().resolve()
        raw = path.read_bytes()
        records = json.loads(raw)
        if not isinstance(records, list) or not records:
            raise ValueError(f"Expected a nonempty station trial list in {path}")
        scenarios.add(scenario)
        sources.append({"label": label, "scenario": scenario, "path": str(path),
                        "sha256": hashlib.sha256(raw).hexdigest(), "records": len(records)})
        for record in records:
            if not isinstance(record, dict):
                raise ValueError("Each trial must be a JSON object")
            engine, revision, repeat = record.get("engine"), record.get("revision"), record.get("repeat")
            if not isinstance(engine, str) or not engine or not isinstance(revision, str) or not revision:
                raise ValueError("Each trial requires engine and revision strings")
            if isinstance(repeat, bool) or not isinstance(repeat, int) or repeat < 1:
                raise ValueError("Each trial requires a positive integer repeat")
            wall_s = _number(record.get("wall_s"), "wall_s", allow_none=False)
            if wall_s <= 0:
                raise ValueError("wall_s must be positive")
            identity = (label, engine, revision, repeat)
            if identity in seen:
                raise ValueError(f"Duplicate trial {identity}")
            seen.add(identity)
            series = (label, engine)
            if series in label_identity and label_identity[series] != revision:
                raise ValueError(f"Group {label!r}, engine {engine!r} mixes revisions")
            label_identity[series] = revision
            values = {key: _number(record.get(key), key) for key in METRICS if key != "resource_coverage_pct"}
            for key, value in values.items():
                if value is not None and key != "worst_step_start_offset_ms" and value < 0:
                    raise ValueError(f"{key} must be nonnegative")
            for key in ("over_budget_pct", "late_finish_pct"):
                if values[key] is not None and values[key] > 100:
                    raise ValueError(f"{key} cannot exceed 100")
            vram_samples = record.get("vram_samples")
            if vram_samples is not None and (isinstance(vram_samples, bool) or
                    not isinstance(vram_samples, int) or vram_samples < 0):
                raise ValueError("vram_samples must be a nonnegative integer or null")
            coverage_s = _number(record.get("resource_coverage_s"), "resource_coverage_s")
            values["resource_coverage_pct"] = None if coverage_s is None else 100 * coverage_s / wall_s
            if values["resource_coverage_pct"] is not None and not 0 <= values["resource_coverage_pct"] <= 100.001:
                raise ValueError("Resource coverage must fit within the trial window")
            if vram_samples in (None, 0):
                values["peak_compute_vram_mib"] = None
            row = {"label": label, "scenario": scenario, "engine": engine, "revision": revision,
                   "repeat": repeat, "wall_s": wall_s, "vram_samples": vram_samples,
                   "trace_sha256": record.get("trace_sha256"), "source": str(path), **values}
            rows.append(row)
    if len(scenarios) != 1:
        raise ValueError("All plotted groups must use the same acquisition scenario")
    return rows, sources


def summarize(rows):
    """Return run-level values and across-run median/min/max for every metric."""
    grouped = {}
    for row in rows:
        key = (row["label"], row["engine"], row["revision"])
        grouped.setdefault(key, []).append(row)
    result = []
    for (label, engine, revision), records in grouped.items():
        metrics = {}
        for name in METRICS:
            values = [row[name] for row in records if row[name] is not None]
            metrics[name] = {"count": len(values), "median": median(values) if values else None,
                             "min": min(values) if values else None, "max": max(values) if values else None}
        result.append({"label": label, "engine": engine, "revision": revision,
                       "runs": len(records), "metrics": metrics})
    return result


def _svg_text(x, y, text, size=12, extra=""):
    return f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" {extra}>{html.escape(str(text))}</text>'


def plot_metrics(path, title, metric_names, rows, summary):
    """Write panel plots with per-run points and across-run median bars."""
    width, panel_width, panel_height = 1100, 330, 210
    columns = 3
    panel_rows = (len(metric_names) + columns - 1) // columns
    height = 125 + panel_rows * panel_height + 34 * len(summary)
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
             '<rect width="100%" height="100%" fill="white"/>',
             '<g font-family="sans-serif" fill="#172b3a">',
             _svg_text(30, 35, title, 22),
             _svg_text(30, 59, "Dots are individual trials. Horizontal marks are medians across trials.", 12),
             _svg_text(30, 77, f'Scenario: {rows[0]["scenario"]}. P50–P99.9 are within-trial statistics.', 12)]
    keys = [(s["label"], s["engine"], s["revision"]) for s in summary]
    for index, name in enumerate(metric_names):
        x = 50 + (index % columns) * (panel_width + 20)
        y = 100 + (index // columns) * panel_height
        values = [r[name] for r in rows if r[name] is not None]
        parts.append(_svg_text(x, y, METRICS[name], 14, 'font-weight="bold"'))
        left, right, top, bottom = x + 50, x + panel_width - 10, y + 24, y + 150
        if not values:
            parts.append(_svg_text(left, top + 30, "Unavailable", 12))
            continue
        low, high = min(0.0, min(values)), max(0.0, max(values))
        if low == high:
            high = low + 1.0
        span = high - low
        low -= span * .05 if low < 0 else 0
        high += span * .08
        def pos(value):
            return bottom - (value - low) / (high - low) * (bottom - top)
        for tick in range(3):
            value = low + (high - low) * tick / 2
            ty = pos(value)
            parts.append(f'<line x1="{left}" y1="{ty:.2f}" x2="{right}" y2="{ty:.2f}" stroke="#d9e2e8"/>')
            parts.append(_svg_text(left - 5, ty + 4, f"{value:.3g}", 10, 'text-anchor="end"'))
        for group_index, key in enumerate(keys):
            cx = left + (right - left) * (group_index + .5) / len(keys)
            matching = [r[name] for r in rows if (r["label"], r["engine"], r["revision"]) == key and r[name] is not None]
            color = COLORS[group_index % len(COLORS)]
            for run_index, value in enumerate(matching):
                offset = ((run_index % 7) - 3) * 3
                parts.append(f'<circle cx="{cx + offset:.2f}" cy="{pos(value):.2f}" r="3" fill="{color}" opacity=".7"/>')
            if matching:
                sy = pos(median(matching))
                parts.append(f'<line x1="{cx - 10:.2f}" y1="{sy:.2f}" x2="{cx + 10:.2f}" y2="{sy:.2f}" stroke="{color}" stroke-width="3"/>')
            parts.append(_svg_text(cx, bottom + 17, str(group_index + 1), 10, 'text-anchor="middle"'))
    legend_y = 100 + panel_rows * panel_height
    for i, item in enumerate(summary):
        label = f'{i + 1}. {item["label"]} / {item["engine"]} / {item["revision"][:12]} / n={item["runs"]}'
        parts.append(f'<circle cx="36" cy="{legend_y + 24 * i - 4}" r="4" fill="{COLORS[i % len(COLORS)]}"/>')
        parts.append(_svg_text(50, legend_y + 24 * i, label, 12))
    parts.append('</g></svg>\n')
    path.write_text("\n".join(parts), encoding="utf-8")


def plot_worst_lateness(path, rows, summary):
    """Draw each trial's start offset against its worst step's compute time."""
    width, height = 920, 430 + 24 * len(summary)
    left, right, top, bottom = 90, 860, 90, 370
    paired = [r for r in rows if r["worst_step_start_offset_ms"] is not None
              and r["worst_step_compute_ms"] is not None]
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
             '<rect width="100%" height="100%" fill="white"/>', '<g font-family="sans-serif" fill="#172b3a">',
             _svg_text(30, 32, "Start offset and computation at each trial's worst completion", 18),
             _svg_text(30, 56, f'Scenario: {rows[0]["scenario"]}. Each point refers to the same step.', 12)]
    if not paired:
        parts.append(_svg_text(left, top + 30, "Unavailable", 12))
    else:
        xs = [r["worst_step_start_offset_ms"] for r in paired]
        ys = [r["worst_step_compute_ms"] for r in paired]
        xmin, xmax = min(0., min(xs)), max(0., max(xs))
        ymin, ymax = min(0., min(ys)), max(0., max(ys))
        if xmin == xmax:
            xmax += 1
        if ymin == ymax:
            ymax += 1
        xmax += .08 * (xmax - xmin)
        ymax += .08 * (ymax - ymin)
        for tick in range(4):
            xv, yv = xmin + (xmax - xmin) * tick / 3, ymin + (ymax - ymin) * tick / 3
            px, py = left + (right - left) * tick / 3, bottom - (bottom - top) * tick / 3
            parts.append(f'<line x1="{px:.2f}" y1="{top}" x2="{px:.2f}" y2="{bottom}" stroke="#d9e2e8"/>')
            parts.append(f'<line x1="{left}" y1="{py:.2f}" x2="{right}" y2="{py:.2f}" stroke="#d9e2e8"/>')
            parts.append(_svg_text(px, bottom + 17, f"{xv:.3g}", 10, 'text-anchor="middle"'))
            parts.append(_svg_text(left - 7, py + 4, f"{yv:.3g}", 10, 'text-anchor="end"'))
        keys = [(s["label"], s["engine"], s["revision"]) for s in summary]
        for row in paired:
            index = keys.index((row["label"], row["engine"], row["revision"]))
            x = left + (row["worst_step_start_offset_ms"] - xmin) / (xmax - xmin) * (right - left)
            y = bottom - (row["worst_step_compute_ms"] - ymin) / (ymax - ymin) * (bottom - top)
            parts.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="5" fill="{COLORS[index % len(COLORS)]}"/>')
            parts.append(_svg_text(x + 7, y - 4, f'{index + 1}.{row["repeat"]}', 10))
    parts.append(_svg_text((left + right) / 2, bottom + 40, "Actual start minus scheduled start (ms)", 12,
                           'text-anchor="middle"'))
    parts.append(_svg_text(22, top + 10, "Compute (ms)", 12))
    for i, item in enumerate(summary):
        label = f'{i + 1}. {item["label"]} / {item["engine"]} / {item["revision"][:12]} / n={item["runs"]}'
        parts.append(f'<circle cx="36" cy="{420 + 24 * i - 4}" r="4" fill="{COLORS[i % len(COLORS)]}"/>')
        parts.append(_svg_text(50, 420 + 24 * i, label, 12))
    parts.append('</g></svg>\n')
    path.write_text("\n".join(parts), encoding="utf-8")


def write_results(output, rows, sources, command):
    """Create a fresh output directory with plots and machine-readable provenance."""
    output.mkdir(parents=True, exist_ok=False)
    summary = summarize(rows)
    data = {"created_utc": datetime.now(timezone.utc).isoformat(), "scenario": rows[0]["scenario"],
            "sources": sources, "command": command, "runs": rows, "groups": summary,
            "notes": ["Each dot is one trial. Percentiles are within a trial, group summaries are across trials.",
                      "VRAM is unavailable if the source has no compute VRAM samples. Graphics memory is excluded.",
                      "Resource coverage is the resource sample window divided by trial wall duration.",
                      "Source labels and scenario are supplied by the operator and cannot be verified from the report."]}
    (output / "station-plots.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    with (output / "station-plots.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    plot_metrics(output / "compute.svg", "Step computation time (ms)",
                 ["p50_ms", "p95_ms", "p99_ms", "p99_9_ms", "max_compute_ms"], rows, summary)
    plot_metrics(output / "deadlines.svg", "Calculation and completion deadlines",
                 ["over_budget_pct", "late_finish_pct"], rows, summary)
    plot_metrics(output / "resources.svg", "Process-tree resources and coverage",
                 ["mean_cpu_pct", "peak_rss_mib", "peak_compute_vram_mib", "resource_coverage_pct"], rows, summary)
    plot_worst_lateness(output / "worst-lateness.svg", rows, summary)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--group", action="append", required=True, help="LABEL=SCENARIO=PATH; repeat for each report")
    parser.add_argument("--output", required=True, type=Path, help="New output directory")
    args = parser.parse_args(argv)
    try:
        rows, sources = load_groups(args.group)
        write_results(args.output, rows, sources, argv if argv is not None else sys.argv[1:])
    except (ValueError, OSError, json.JSONDecodeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
