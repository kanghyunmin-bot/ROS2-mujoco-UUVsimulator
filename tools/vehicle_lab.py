"""Inspect, build and replay locally calibrated vehicles without changing the live station."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from tools.vehicle_inputs import inspect_source
from tools import refit_heave as fit, refit_report
from real2sim_auto import write_json


def onboard_summary(output, selected, prefix="newton-mujoco"):
    """Return comparable pooled RMSEs on regression windows after model selection."""
    training = output / "fit"
    data = json.loads((training / f"{prefix}-results.json").read_text())
    if data["selected"] != selected:
        raise ValueError("Unexpected candidate after replay")
    pooled = data["regression"]["pooled"]
    metrics = []
    for h in ("1", "3", "5", "10"):
        a, b = [pooled[k]["horizons"][h]["relative_depth_m"]["rmse"][0] for k in ("standard", selected)]
        metrics.append(dict(label=f"Depth change · {h} s", unit="m", baseline=a, candidate=b))
    return dict(selected=selected, metrics=metrics, requires_review=any(
        data[s]["pooled"][selected]["contact_steps"] for s in ("training", "regression")))


def onboard(source, output, jobs):
    fit.setup_environment()
    fit.streams_for.cache_clear()
    root = output / "fit"
    print("Searching the 29 profiles on five training trials", flush=True)
    fit.search(source, root, jobs)
    print("Replaying the frozen selection with Newton CPU", flush=True)
    fit.confirm(source, root, "newton-mujoco")
    refit_report.report(source, root, output / "comparison")
    selected = fit.check_freeze(source, root)
    return onboard_summary(output, selected)


def build(source, output, *, jobs=2, evaluations=35, device="cpu", **options):
    """Create a new result. Consumers use the final result file as the completion marker."""
    source, output = Path(source).resolve(), Path(output).resolve()
    if not 1 <= jobs <= 8 or not 1 <= evaluations <= 100:
        raise ValueError("Choose 1–8 jobs and 1–100 evaluations")
    if output.is_relative_to(source):
        raise ValueError("Choose a new output directory outside the input folder")
    info = inspect_source(source, **options)
    if info["errors"]:
        raise ValueError(" / ".join(info["errors"]))
    output.mkdir(parents=True, exist_ok=False)
    write_json(output / "inputs.json", info)
    if info["kind"] == "dfki" and device == "cpu":
        result = onboard(source, output, jobs)
    else:
        raise ValueError("Unsupported inputs or device")
    result.update(version=1, name=output.name, vehicle=info["name"], source=str(source), kind=info["kind"],
                  device=device, trials=info["holdout"], notes=info["warnings"], path=str(output))
    write_json(output / "result.tmp", result)
    (output / "result.tmp").rename(output / "result.json")
    print("Saved", output / "result.json", flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    for name in ("inspect", "build"):
        cli = commands.add_parser(name)
        cli.add_argument("source", type=Path)
        cli.add_argument("--mapping", type=json.loads)
        cli.add_argument("--overrides", type=json.loads)
        if name == "build":
            cli.add_argument("--output", type=Path, required=True)
            cli.add_argument("--jobs", type=int, default=2)
            cli.add_argument("--evaluations", type=int, default=35)
            cli.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    opts = vars(parser.parse_args())
    command = opts.pop("action")
    try:
        if command == "inspect":
            report = inspect_source(opts.pop("source"), **opts)
            print(json.dumps(report, indent=2, allow_nan=False))
            if report["errors"]:
                raise SystemExit(1)
        else:
            build(**opts)
    except (OSError, KeyError, ValueError, TypeError, RuntimeError) as exc:
        parser.exit(1, f"Vehicle Lab: {exc}\n")


if __name__ == "__main__":
    main()
