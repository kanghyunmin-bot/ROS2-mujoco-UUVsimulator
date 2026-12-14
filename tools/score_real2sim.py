"""Freeze a training-only multihorizon choice and score archived regression windows."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import hashlib
from html import escape
import json
import math
from pathlib import Path

HORIZONS = (1, 3, 5, 10)
TRAINING = {"random", "circle", "5m", "10m", "15m"}
REGRESSION = {"7m", "12m", "14m", "serpentine"}
METRICS = {"relative_depth_m": 1, "rates_rad_s": 3}
SCALES = {"depth_m": .5, "body_rates_rad_s": .2}


def digest(value):
    content = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    return hashlib.sha256(content).hexdigest()


def load(path):
    return json.loads(path.read_text())


def validate_contract(data):
    if set(data["training_trials"]) != TRAINING or set(data["regression_trials"]) != REGRESSION:
        raise ValueError("Unexpected trial split")
    if data["objective_scales"] != SCALES or tuple(data["horizons_s"]) != HORIZONS:
        raise ValueError("Unexpected objective scales or horizons")
    if data.get("regression_independent") is not False:
        raise ValueError("Archived regression independence must be explicitly false")


def score_windows(windows, allowed_trials):
    """Compute sample-weighted RMSE and normalized score from stored window summaries."""
    if not windows or {row["trial"] for row in windows} != allowed_trials:
        raise ValueError("Missing or unexpected trials")
    identities = [(row["trial"], row["start_s"]) for row in windows]
    if len(identities) != len(set(identities)):
        raise ValueError("Duplicate trial windows")
    result = {}
    objective = []
    for horizon in HORIZONS:
        pooled = {}
        for name, dimensions in METRICS.items():
            counts, values = [], []
            for row in windows:
                metric = row["horizons"][str(horizon)][name]
                count, rmse = metric["n"], metric["rmse"]
                if (type(count) is not int or count <= 0 or len(rmse) != dimensions
                        or any(not math.isfinite(float(x)) or x < 0 for x in rmse)):
                    raise ValueError("Invalid metric samples or RMSE")
                counts.append(count)
                values.append(rmse)
            count = sum(counts)
            pooled[name] = [math.sqrt(sum(n * float(v[i]) ** 2 for n, v in zip(counts, values)) / count)
                            for i in range(dimensions)]
        result[str(horizon)] = pooled
        depth = pooled["relative_depth_m"][0] / SCALES["depth_m"]
        rates = pooled["rates_rad_s"]
        objective.append((depth ** 2 + sum((x / SCALES["body_rates_rad_s"]) ** 2 for x in rates) / 3) / 2)
    return {"horizons": result, "objective": sum(objective) / len(objective)}


def validate_candidates(data, split, names):
    section = data[split]
    expected = TRAINING if split == "training" else REGRESSION
    if set(section["sources"]) != expected:
        raise ValueError("Source trial split mismatch")
    seen = set()
    for trial, entry in section["sources"].items():
        source = entry["source"]
        source_hash = source["source_sha256"]["rc-out"]
        if source["trial"] != trial or not source_hash or source_hash in seen:
            raise ValueError("Invalid or duplicate source")
        seen.add(source_hash)
    reference = None
    scores = {}
    for name in names:
        windows = section["windows"][name]
        identities = {(row["trial"], row["start_s"]) for row in windows}
        if reference is None:
            reference = identities
        elif reference != identities:
            raise ValueError("Candidates use different trial windows")
        scores[name] = score_windows(windows, expected)
    return scores


def choose(training):
    validate_contract(training)
    if "regression" in training:
        raise ValueError("Selection input must not contain regression results")
    names = sorted(training["training"]["windows"])
    if not names or set(names) != set(training["profile_sha256"]):
        raise ValueError("Candidate profiles do not match training results")
    scores = validate_candidates(training, "training", names)
    winner = min(names, key=lambda name: (scores[name]["objective"], name))
    return winner, scores


def freeze(training_path, output):
    training = load(training_path)
    winner, scores = choose(training)
    output.mkdir(parents=True, exist_ok=False)
    record = dict(schema=1, created_utc=datetime.now(timezone.utc).isoformat(),
                  training_file=str(training_path.resolve()), training_sha256=digest(training["training"]),
                  profiles_sha256=training["profile_sha256"], engine=training["engine"],
                  config_sha256=training["config_sha256"], selected=winner, scores=scores,
                  selection="minimum normalized training objective; no timing feasibility constraint",
                  horizons_s=HORIZONS, objective_scales=SCALES,
                  note="Regression trials were previously analyzed and are not independent new data.")
    (output / "freeze.json").write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
    return record


def plot(path, names, scores, metric, component, title, ylabel):
    all_values = [scores[name]["horizons"][str(h)][metric][component] for name in names for h in HORIZONS]
    ymax = max(max(all_values) * 1.08, 1.e-12)
    colors = ("#005a9c", "#d55e00", "#009e73")
    elements = ['<svg xmlns="http://www.w3.org/2000/svg" width="720" height="440" viewBox="0 0 720 440">',
                '<rect width="720" height="440" fill="white"/>',
                f'<text x="360" y="25" text-anchor="middle" font-family="sans-serif">{escape(title)}</text>',
                '<path d="M 85 50 V 360 H 680" fill="none" stroke="black"/>']
    for i in range(6):
        y = 360 - 310 * i / 5
        elements.append(f'<text x="75" y="{y+4}" text-anchor="end" font-family="sans-serif" font-size="11">{ymax*i/5:.3g}</text>')
    for h in HORIZONS:
        x = 85 + 595 * (h-1)/9
        elements.append(f'<text x="{x}" y="380" text-anchor="middle" font-family="sans-serif" font-size="11">{h}</text>')
    for i, name in enumerate(names):
        color = colors[i % len(colors)]
        points = " ".join(f'{85+595*(h-1)/9:.2f},{360-310*scores[name]["horizons"][str(h)][metric][component]/ymax:.2f}' for h in HORIZONS)
        elements.extend((f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2"/>',
                         f'<text x="{100+i*220}" y="426" font-family="sans-serif" font-size="11" fill="{color}">{escape(name)}</text>'))
    elements.extend(('<text x="385" y="402" text-anchor="middle" font-family="sans-serif" font-size="12">Horizon [s]</text>',
                     f'<text x="20" y="200" transform="rotate(-90 20 200)" text-anchor="middle" font-family="sans-serif" font-size="12">{escape(ylabel)}</text>', '</svg>'))
    path.write_text("\n".join(elements) + "\n")


def evaluate(freeze_path, results_path, output, baseline=None):
    frozen, results = load(freeze_path), load(results_path)
    validate_contract(results)
    if (frozen["schema"] != 1 or frozen["training_sha256"] != digest(results["training"])
            or frozen["profiles_sha256"] != results["profile_sha256"]
            or frozen["config_sha256"] != results["config_sha256"] or frozen["engine"] != results["engine"]):
        raise ValueError("Frozen training provenance does not match results")
    training_only = {k: v for k, v in results.items() if k != "regression"}
    winner, scores = choose(training_only)
    if frozen["selected"] != winner or frozen["scores"] != scores:
        raise ValueError("Frozen choice does not match training-only selection")
    names = list(dict.fromkeys([winner] + ([baseline] if baseline else [])))
    if any(name not in results["regression"]["windows"] or name not in results["profile_sha256"] for name in names):
        raise ValueError("Selected or baseline candidate has no archived regression windows")
    # Check the two splits use disjoint underlying PWM recordings.
    trial_sources = [entry["source"]["source_sha256"]["rc-out"] for section in ("training", "regression")
                     for entry in results[section]["sources"].values()]
    if len(trial_sources) != len(set(trial_sources)):
        raise ValueError("Source leakage between training and regression")
    selected_scores = validate_candidates(results, "regression", names)
    rows = []
    for name in names:
        for window in results["regression"]["windows"][name]:
            for h in HORIZONS:
                summary = window["horizons"][str(h)]
                rates = summary["rates_rad_s"]["rmse"]
                rows.append(dict(candidate=name, trial=window["trial"], start_s=window["start_s"], horizon_s=h,
                                 depth_rmse_m=summary["relative_depth_m"]["rmse"][0],
                                 roll_rate_rmse_rad_s=rates[0], pitch_rate_rmse_rad_s=rates[1],
                                 yaw_rate_rmse_rad_s=rates[2], depth_samples=summary["relative_depth_m"]["n"],
                                 rate_samples=summary["rates_rad_s"]["n"], contact_steps=window["contact_steps"]))
    output.mkdir(parents=True, exist_ok=False)
    with (output / "windows.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    plot(output / "depth.svg", names, selected_scores, "relative_depth_m", 0, "Relative depth RMSE", "RMSE [m]")
    for i, axis in enumerate(("roll", "pitch", "yaw")):
        plot(output / f"{axis}_rate.svg", names, selected_scores, "rates_rad_s", i,
             f"{axis.title()} rate RMSE", "RMSE [rad/s]")
    report = dict(created_utc=datetime.now(timezone.utc).isoformat(), freeze_sha256=digest(frozen),
                  results_sha256=hashlib.sha256(results_path.read_bytes()).hexdigest(), selected=winner,
                  baseline=baseline, engine=results["engine"], scores=selected_scores,
                  trials=sorted(REGRESSION), regression_independent=False,
                  objective_scales=SCALES, horizons_s=HORIZONS,
                  metric_scope="Relative depth from pressure and measured body angular-rate residuals only",
                  caveats=["Regression trials were previously analyzed and are not independent new data.",
                           "Open-loop replay assumes zero initial linear velocity.",
                           "No measured position, linear velocity, full attitude or independent added mass is inferred.",
                           "Contact steps can confound free-water comparisons.",
                           "Training selection ignores archived shared-host performance costs."])
    (output / "evaluation.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    a = commands.add_parser("freeze")
    a.add_argument("training", type=Path)
    a.add_argument("output", type=Path)
    b = commands.add_parser("evaluate")
    b.add_argument("freeze", type=Path)
    b.add_argument("results", type=Path)
    b.add_argument("output", type=Path)
    b.add_argument("--baseline")
    args = parser.parse_args()
    if args.action == "freeze":
        result = freeze(args.training, args.output)
    else:
        result = evaluate(args.freeze, args.results, args.output, args.baseline)
    print(json.dumps({"selected": result["selected"]}))


if __name__ == "__main__":
    main()
