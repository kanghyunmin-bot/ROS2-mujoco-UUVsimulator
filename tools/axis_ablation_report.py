"""Publish compact tables and an SVG from measured offline calibration results."""
import argparse
import html
import json
from pathlib import Path


def report(run, output):
    source = json.loads((run / "results.json").read_text())
    output.mkdir(parents=True, exist_ok=True)
    compact = {k: v for k, v in source.items() if k not in ("training", "regression")}
    for split in ("training", "regression"):
        compact[split] = {k: source[split][k] for k in ("pooled", "sources")}
    (output / "calibration-summary.json").write_text(json.dumps(compact, indent=2, allow_nan=False) + "\n")
    lines = [
        "# Offline multihorizon calibration",
        "",
        "The candidate search reuses the production recorded-PWM replay. It does not change deployed profiles.",
        "Training runs: random, circle, 5m, 10m, 15m. Regression runs: 7m, 12m, 14m, serpentine.",
        "The regression recordings were analyzed previously and are not independent external validation.",
        "",
        f'{source["training_windows_per_trial"]} fixed 10 s window(s) per training trial were used; regression uses three fixed windows per trial.',
        "Initial linear velocity is assumed zero. Attitude, body rates and pressure initialize each window.",
        "The objective averages normalized squared depth and body-rate RMSE equally across 1, 3, 5 and 10 s.",
        "Depth scale: 0.5 m. Rate scale: 0.2 rad/s. These scales were fixed before scoring.",
        "The finite candidate set replaces each CFD translation axis independently, brackets standard heave damping by 0.5 and 2, and includes the previous DFKI fit as a distinct candidate.",
        "This is a bounded candidate calibration, not a globally optimized parameter identification.",
        "",
        "Accuracy-selected candidate: " + str(source["accuracy_selected"]) + ".",
        "Exploratory cost-constrained candidate: " + str(source["exploratory_cost_selected"]) + ".",
        f'The P99 ceiling ({source["cost_constraints"]["p99_ms"]} ms) is independent of the strict fraction limit: fewer than {100 * source["cost_constraints"]["over_0.5ms_fraction"]}% of samples may exceed the fixed 0.5 ms reference.',
        "A null cost selection means no candidate satisfied both configured limits.",
        "Selection was frozen in training_selection.json before regression replay.",
        "",
        "The DFKI replay uses a 1 ms physics step. The 0.5 ms cost threshold is a model-screening target for future 2000 Hz operation, not the replay timestep.",
        "Costs measure run_step after the first 100 steps per window, excluding startup and sensor publication.",
        "They were collected on a shared host and do not establish full-loop 2000 Hz compliance.",
        "No candidate has been promoted. Accurate coefficients can compensate for missing tether effects or initial velocity.",
        "",
    ]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="610" viewBox="0 0 1000 610">',
           '<rect width="1000" height="610" fill="white"/>',
           '<text x="35" y="32" font-family="sans-serif" font-size="20">Cumulative relative depth RMSE on reused regression recordings</text>']
    colors = ("#165788", "#c13d20", "#35813c", "#8144a5")
    for split in ("training", "regression"):
        lines += ["## " + split.title(), "",
                  "| Candidate | Objective | Depth 1 s (m) | 3 s | 5 s | 10 s | Rate 10 s x/y/z (rad/s) | Step P99 (ms) | Over 0.5 ms | Contacts |",
                  "| --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |"]
        for name, score in source[split]["pooled"].items():
            depths = [score["horizons"][str(h)]["relative_depth_m"]["rmse"][0] for h in (1, 3, 5, 10)]
            rates = score["horizons"]["10"]["rates_rad_s"]["rmse"]
            fields = [name, f'{score["objective"]:.5f}', *[f"{x:.5f}" for x in depths],
                      "/".join(f"{x:.4f}" for x in rates), f'{score["cost"]["p99_ms"]:.4f}',
                      f'{100 * score["cost"]["over_budget_fraction"]:.2f}%',
                      str(score["contact_steps"])]
            lines.append("| " + " | ".join(fields) + " |")
        lines.append("")
    pooled = source["regression"]["pooled"]
    ymax = max(s["horizons"][str(h)]["relative_depth_m"]["rmse"][0]
               for s in pooled.values() for h in (1, 3, 5, 10)) * 1.15
    ymax = max(ymax, .01)
    for i in range(6):
        y = 490 - i * 80
        value = ymax * i / 5
        svg += [f'<path d="M80 {y} H900" stroke="#dddddd"/>',
                f'<text x="15" y="{y + 5}" font-family="sans-serif">{value:.3f} m</text>']
    for index, (name, score) in enumerate(pooled.items()):
        points = []
        color = colors[index % len(colors)]
        for j, h in enumerate((1, 3, 5, 10)):
            value = score["horizons"][str(h)]["relative_depth_m"]["rmse"][0]
            x, y = 100 + j * 250, 490 - value / ymax * 400
            points.append(f"{x},{y}")
            svg.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{color}"/>')
        svg += [f'<polyline points="{" ".join(points)}" stroke="{color}" fill="none" stroke-width="3"/>',
                f'<text x="{85 + index * 220}" y="575" fill="{color}" font-family="sans-serif">{html.escape(name)}</text>']
    for j, h in enumerate((1, 3, 5, 10)):
        svg.append(f'<text x="{90 + j * 250}" y="520" font-family="sans-serif">{h} s</text>')
    svg += ['<text x="80" y="550" font-family="sans-serif">Training-only selection; 12 regression windows; zero initial linear velocity</text>', "</svg>"]
    (output / "calibration-depth.svg").write_text("\n".join(svg) + "\n")
    lines += ["![Regression depth error](calibration-depth.svg)", "",
              "## Reproduction", "", "```bash",
              "OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 .venv/bin/python tools/calibrate_horizons.py RAW OUTPUT",
              ".venv/bin/python tools/axis_ablation_report.py OUTPUT docx/validation/calibration",
              "```", "",
              "Raw residuals, per-step timings, candidate files, source hashes and selection checkpoint are retained in the external run directory.",
              "Full-loop isolated timing, broader training windows, additional parameters and independent recordings remain future validation.",
              ""]
    (output / "calibration.md").write_text("\n".join(lines))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    report(args.run, args.output)
