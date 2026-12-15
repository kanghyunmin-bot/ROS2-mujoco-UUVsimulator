"""Bridge imported vehicles to the same v1 CPU fitter and recorded PWM replay."""
from __future__ import annotations

from argparse import Namespace
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np

from tools.vehicle_inputs import cal, convert_trials, read_spec
from tools.ut27_results import table
from tools.refit_report import _line, _svg, _text
import real2sim_auto as auto
from import_geometry import build_geometry


def prepare(root, destination, kind, **options):
    """Create self-contained inputs, preserving measured data and installed profiles."""
    destination.mkdir(exist_ok=False)
    if kind == "import":
        spec = read_spec(root, **options)
        geometry = build_geometry(root, spec, destination)
        auto.write_json(destination / "geometry.json", geometry)
        auto.write_json(destination / "import-settings.json", spec)
        manifest = {k: spec[k] for k in ("version", "name", "base_profile", "sensors",
                                         "thrusters", "train", "holdout")}
        manifest["scene"] = geometry["scene"]
        manifest["gravity_m_s2"] = spec["water"]["gravity_m_s2"]
        print("Converting bag timestamps, motor commands and observations", flush=True)
        convert_trials(root, spec, destination / "trials")
    else:
        spec = auto.read_package(root)[0]
        manifest = dict(spec)
        build_geometry(root, {**spec, "model": spec["scene"]}, destination)
        for trial in spec["train"] + spec["holdout"]:
            target = destination / "trials" / trial
            target.mkdir(parents=True)
            for name in ("metadata.json", "pwm.csv", "real.csv", "voltage.csv"):
                shutil.copyfile(auto.package_file(root, f"trials/{trial}/{name}"), target / name)
    for key, filename in (("profile_file", "profiles.json"), ("thruster_perf_file", "thrusters.json")):
        shutil.copyfile(auto.package_file(root, spec[key]), destination / filename)
        manifest[key] = filename
    auto.write_json(destination / "vehicle.json", manifest)
    auto.read_package(destination)


def _plot(output, metrics, traces, trial):
    """Show paired RMSEs and one complete residual track per observable."""
    svg = _svg("Recorded replay residuals", 1080, 660)
    svg += [_text(35, 39, "Recorded replay residuals", 24, weight=700),
            _text(35, 68, f"Holdout RMSE across all trials     /     Signed error on {trial} (simulation minus recording)", 15)]
    for x, color, label in ((202, "#77869b", "Initial"), (326, "#007e78", "Selected")):
        svg += [_line(x, 99, x+18, 99, color, 4), _text(x+24, 104, label, 14)]
    for index, metric in enumerate(metrics):
        axis = metric["label"]
        y = 152 + 84*index
        rows = [r for r in traces if r["trial"] == trial and r["axis"] == axis.lower()]
        bound = max(max(abs(r["error"]) for r in rows), 1e-8)
        duration = max(r["time_s"] for r in rows) or 1.
        svg += [_text(35, y+4, f"{axis} ({metric['unit']})", 15, weight=700),
                _text(488, y+4, f"±{bound:.3g}", 12), _line(565, y, 1030, y, "#b9c6cf")]
        for model, x, color, key in (("nominal", 202, "#77869b", "baseline"),
                                     ("candidate", 326, "#007e78", "candidate")):
            svg.append(_text(x, y+4, f"{metric[key]:.5g}", 16, color))
            points = " ".join(f"{565+r['time_s']*465/duration:.2f},{y-30*r['error']/bound:.2f}"
                              for r in rows if r["model"] == model)
            svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="1.6"/>')
        svg.extend([_text(565, y+44, "0 s", 11), _text(1030, y+44, f"{duration:.2f} s", 11, anchor="end")])
    svg.append(_text(35, 640, "Each row has its own scale. Heave and yaw are relative to the initial sample.", 14))
    (output / "comparison.svg").write_text("\n".join(svg + ["</svg>"]) + "\n")


def _metrics(bundle, report, output):
    """Pool squared errors across paired holdout samples, never across unlike axes."""
    metrics, horizons, traces = [], [], []
    trials = [name for name, row in report["trials"].items() if row["split"] == "holdout"]
    rows = [report["comparison"][name]["metrics"] for name in trials]
    for group in zip(*rows, strict=True):
        count = sum(item["samples"] for item in group)
        values = {key: float(np.sqrt(sum(item["samples"] * item["rmse"][variant] ** 2 for item in group) / count))
                  for key, variant in (("baseline", "nominal"), ("candidate", "candidate"))}
        metrics.append(dict(label=group[0]["axis"], unit=group[0]["unit"], **values))
    for trial in trials:
        track = np.genfromtxt(bundle / "replays" / trial / "aligned.csv", names=True, delimiter=",")
        times = track["t_s"] - track["t_s"][0]
        for metric in metrics:
            axis = metric["label"].lower()
            ok = track[axis + "_valid"] > 0
            real = track[axis + "_measured"]
            for variant in ("nominal", "candidate"):
                residual = track[axis + "_" + variant] - real
                for t, error in zip(times[ok], residual[ok], strict=True):
                    traces.append(dict(trial=trial, axis=axis, unit=metric["unit"], model=variant,
                                       time_s=float(t), error=float(error)))
                for horizon in (1, 3, 5, 10):
                    # A partially recorded last interval cannot represent a longer horizon.
                    if times[-1] < horizon - .100001:
                        continue
                    sample = residual[ok & (times <= horizon + 1e-8)]
                    if len(sample) >= 10:
                        horizons.append(dict(trial=trial, axis=axis, unit=metric["unit"], model=variant,
                                             horizon_s=horizon, n=len(sample), bias=float(sample.mean()),
                                             rmse=float(np.sqrt(np.mean(sample**2))),
                                             abs_p95=float(np.percentile(np.abs(sample), 95))))
    _plot(output, metrics, traces, trials[0])
    table(output, "residuals", traces)
    if horizons:
        table(output, "horizons", horizons)
    return metrics


def files_for_replay(output: Path):
    """Fingerprint only replay dependencies and the saved reference trajectories."""
    bundle = output / "vehicle"
    paths = [bundle / f for f in ("vehicle.json", "profiles.json", "thruster_performance.json", "report.json")]
    paths.extend((bundle / "model").rglob("*"))
    paths.extend((output / "package" / "trials").rglob("*"))
    paths.extend(bundle.glob("replays/*/candidate/simulation.csv"))
    return {p.relative_to(output).as_posix(): cal.sha256(p) for p in paths if p.is_file()}


def calibrate(source, output, kind, jobs, evaluations, *, device="cpu", **options):
    package, bundle = output / "package", output / "vehicle"
    prepare(source, package, kind, **options)
    auto.build(Namespace(package=package, output=bundle, headless=True, jobs=jobs, device=device,
                         max_evaluations=evaluations, yaw_target_trial=None, yaw_target_rounds=3))
    report = json.loads((bundle / "report.json").read_text())
    selection = report["fit"]["native_selection"]
    if not selection["training_only"]:
        raise ValueError("Candidate selection must only use training trials")
    metrics = _metrics(bundle, report, output)
    result = dict(metrics=metrics, selected=selection["selected"],
                requires_review=report["validation"]["candidate_requires_review"],
                hashes=files_for_replay(output))
    if device == "cuda":
        screen = report["fit"]["cuda_screen"]
        if not screen["training_only"] or not screen["device"].startswith("cuda:"):
            raise ValueError("Missing on-device, training-only candidate screen")
        result["cuda_screen"] = screen
    return result


def replay(output, result, trial):
    """Rerun a saved held-out trajectory in a fresh process and check every state sample."""
    if files_for_replay(output) != result["hashes"]:
        raise ValueError("The stored vehicle or trial inputs changed")
    bundle = output / "vehicle"
    report = json.loads((bundle / "report.json").read_text())
    if report["trials"][trial]["split"] != "holdout":
        raise ValueError("Choose a held-out trial")
    with tempfile.TemporaryDirectory() as tmp:
        destination = Path(tmp) / "replay"
        cmd = auto.replay_command(bundle, report, trial, "candidate", destination)
        auto.run_replay(cmd, Path(tmp) / "replay.log")
        saved = bundle / "replays" / trial / "candidate" / "simulation.csv"
        reference, actual = [np.loadtxt(p, delimiter=",", skiprows=1, ndmin=2)
                             for p in (saved, destination / "simulation.csv")]
        if (actual.shape != reference.shape or not np.isfinite(actual).all()
                or not np.allclose(actual, reference, atol=1e-8, rtol=1e-8)):
            raise ValueError("Saved and replayed vehicle trajectories differ")
        return dict(trial=trial, samples=len(actual), max_absolute_difference=float(np.max(abs(actual-reference))))
