"""Compute a training-only accuracy and step-cost frontier from one archived run."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import hashlib
from html import escape
import json
import math
from pathlib import Path

import numpy as np

from tools.score_real2sim import choose, digest

P99_LIMIT_MS = .5
OVER_LIMIT = .01


def finite(value, *, minimum=0.):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value < minimum:
        raise ValueError("Expected a finite nonnegative measurement")
    return float(value)


def dominates(left, right):
    return (left["p99_ms"] <= right["p99_ms"] and left["objective"] <= right["objective"]
            and (left["p99_ms"] < right["p99_ms"] or left["objective"] < right["objective"]))


def build_rows(training):
    """Recalculate matched candidate metrics and the fixed hard-budget gate."""
    _, scores = choose(training)  # Rejects any input with regression results.
    if not training.get("versions") or not all(training["versions"].get(k) for k in ("mujoco", "newton", "warp-lang")):
        raise ValueError("Missing archived software versions")
    if not training.get("engine") or not training.get("timing_scope"):
        raise ValueError("Missing archived engine or timing scope")
    pooled = training["training"].get("pooled", {})
    rows = []
    reference = None
    reference_counts = None
    for candidate, score in scores.items():
        windows = training["training"]["windows"][candidate]
        identity = sorted((window["trial"], window["start_s"], window["timestep_s"]) for window in windows)
        if reference is None:
            reference = identity
        elif identity != reference:
            raise ValueError("Candidates use different trial windows or time steps")
        for _, _, dt in identity:
            if finite(dt) <= 0:
                raise ValueError("Invalid physics time step")
        costs = []
        counts = []
        for window in windows:
            samples = window.get("step_cost_ms")
            if not isinstance(samples, list) or not samples:
                raise ValueError("Missing per-step cost samples")
            counts.append(len(samples))
            costs.extend(finite(value) for value in samples)
        if len(set(counts)) != 1:
            raise ValueError("Unequal per-window timing coverage")
        coverage = sorted((window["trial"], window["start_s"], len(window["step_cost_ms"])) for window in windows)
        if reference_counts is None:
            reference_counts = coverage
        elif reference_counts != coverage:
            raise ValueError("Candidates have different timing coverage")
        objective = finite(score["objective"])
        p50, p99 = (float(x) for x in np.percentile(costs, (50, 99)))
        over = sum(value > P99_LIMIT_MS for value in costs) / len(costs)
        archived = pooled.get(candidate)
        if not isinstance(archived, dict) or not isinstance(archived.get("cost"), dict):
            raise ValueError("Missing archived pooled cost")
        expected = archived["cost"]
        comparisons = ((objective, archived.get("objective")), (p50, expected.get("p50_ms")),
                       (p99, expected.get("p99_ms")), (over, expected.get("over_budget_fraction")))
        if (expected.get("samples") != len(costs) or any(
                not math.isclose(actual, finite(saved), rel_tol=1.e-10, abs_tol=1.e-12)
                for actual, saved in comparisons)):
            raise ValueError("Stored pooled metrics disagree with window measurements")
        rows.append(dict(candidate=candidate, objective=objective, p50_ms=p50, p99_ms=p99,
                         over_0_5ms_fraction=over, samples=len(costs), windows=len(windows),
                         timestep_s=identity[0][2],
                         budget_pass=bool(p99 <= P99_LIMIT_MS and over < OVER_LIMIT)))
    if not rows or len({row["timestep_s"] for row in rows}) != 1:
        raise ValueError("Mixed or missing physics time steps")
    for row in rows:
        row["frontier"] = not any(dominates(other, row) for other in rows)
        row["feasible_frontier"] = bool(row["budget_pass"] and not any(
            dominates(other, row) for other in rows if other["budget_pass"]))
    return rows


def write_svg(path, rows):
    """Plot P99 step computation against the normalized training objective."""
    max_x = max(max(row["p99_ms"] for row in rows), P99_LIMIT_MS) * 1.1
    max_y = max(max(row["objective"] for row in rows), 1.e-9) * 1.1
    x = lambda value: 95 + 570 * value / max_x
    y = lambda value: 370 - 300 * value / max_y
    elements = ['<svg xmlns="http://www.w3.org/2000/svg" width="760" height="470" viewBox="0 0 760 470">',
                '<rect width="760" height="470" fill="white"/>',
                '<text x="380" y="24" text-anchor="middle" font-family="sans-serif">Training accuracy and step-cost frontier</text>',
                '<path d="M 95 70 V 370 H 665" fill="none" stroke="black"/>']
    for i in range(6):
        elements.extend((f'<text x="{x(max_x*i/5):.1f}" y="390" text-anchor="middle" font-family="sans-serif" font-size="11">{max_x*i/5:.3g}</text>',
                         f'<text x="85" y="{y(max_y*i/5)+4:.1f}" text-anchor="end" font-family="sans-serif" font-size="11">{max_y*i/5:.3g}</text>'))
    elements.append(f'<path d="M {x(P99_LIMIT_MS):.2f} 70 V 370" stroke="#777" stroke-dasharray="4 4"/>')
    frontier = sorted((row for row in rows if row["frontier"]), key=lambda row: row["p99_ms"])
    points = " ".join(f'{x(row["p99_ms"]):.2f},{y(row["objective"]):.2f}' for row in frontier)
    elements.append(f'<polyline points="{points}" fill="none" stroke="#005a9c" stroke-width="1.5"/>')
    for row in rows:
        color = "#00753d" if row["budget_pass"] else "#b22424"
        elements.append(f'<circle cx="{x(row["p99_ms"]):.2f}" cy="{y(row["objective"]):.2f}" r="4" fill="{color}"><title>{escape(row["candidate"])} P99={row["p99_ms"]:.6g} ms objective={row["objective"]:.6g} over 0.5 ms={row["over_0_5ms_fraction"]:.4%}</title></circle>')
    elements.extend(('<text x="380" y="418" text-anchor="middle" font-family="sans-serif" font-size="12">P99 run_step computation [ms]</text>',
                     '<text x="22" y="215" transform="rotate(-90 22 215)" text-anchor="middle" font-family="sans-serif" font-size="12">Normalized training objective (lower is better)</text>',
                     '<text x="380" y="447" text-anchor="middle" font-family="sans-serif" font-size="11">Green: both budget conditions pass. Red: at least one fails.</text>', '</svg>'))
    path.write_text("\n".join(elements) + "\n")


def generate(training_path, output, implementation_path=None):
    raw = training_path.read_bytes()
    training = json.loads(raw)
    rows = build_rows(training)
    if implementation_path is not None and not implementation_path.is_file():
        raise FileNotFoundError(implementation_path)
    implementation_path = implementation_path or training_path.parent / "implementation.json"
    implementation = json.loads(implementation_path.read_text()) if implementation_path.exists() else None
    feasible = [row for row in rows if row["budget_pass"]]
    selected = min(feasible, key=lambda row: (row["objective"], row["candidate"]))["candidate"] if feasible else None
    report = dict(created_utc=datetime.now(timezone.utc).isoformat(),
                  source=str(training_path.resolve()), source_sha256=hashlib.sha256(raw).hexdigest(),
                  training_sha256=digest(training["training"]), engine=training["engine"],
                  versions=training["versions"], config_sha256=training["config_sha256"],
                  profile_sha256=training["profile_sha256"], timing_scope=training["timing_scope"],
                  implementation=implementation, implementation_path=str(implementation_path.resolve()) if implementation else None,
                  implementation_sha256=hashlib.sha256(implementation_path.read_bytes()).hexdigest() if implementation else None,
                  stage="Unpaced, training-only archived replay", timing_unit="ms per run_step",
                  objective="Equal-weight normalized relative-depth and body-rate squared errors over 1, 3, 5, 10 s",
                  limits=dict(p99_ms_max=P99_LIMIT_MS, over_0_5ms_fraction_strictly_less_than=OVER_LIMIT),
                  selected_feasible=selected, candidates=rows,
                  missing_metrics=["full-loop RTF", "sensor timing", "SITL timing", "wall deadline lateness", "GPU usage"],
                  limitations=["Accuracy and cost are shared-host training-window measurements, not independent validation.",
                               "P99 and over-budget thresholds apply to run_step only, not closed-loop performance.",
                               "Pareto dominance uses objective and P99 only; the additional over-budget gate is separate.",
                               "Missing implementation provenance is represented as null, never inferred from current checkout."])
    output.mkdir(parents=True, exist_ok=False)
    with (output / "frontier.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (output / "frontier.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    write_svg(output / "frontier.svg", rows)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("training", type=Path, help="Training-only selection JSON")
    parser.add_argument("output", type=Path, help="New output directory")
    parser.add_argument("--implementation", type=Path, help="Archived implementation provenance JSON")
    args = parser.parse_args()
    result = generate(args.training, args.output, args.implementation)
    print(json.dumps({"selected_feasible": result["selected_feasible"]}))


if __name__ == "__main__":
    main()
