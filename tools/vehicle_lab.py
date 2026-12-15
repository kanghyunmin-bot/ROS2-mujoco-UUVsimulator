"""Inspect, build and replay locally calibrated vehicles without changing the live station."""
from __future__ import annotations

import argparse
import json
import tempfile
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
    result = onboard_summary(output, selected)
    result["profile_sha256"] = fit.cal.sha256(root / f"{selected}.json")
    return result


def replay(output, trial=None):
    """Verify the selected offline model in a new process, without changing the archived run."""
    output = output.resolve()
    result = json.loads((output / "result.json").read_text())
    trial = trial or result["trials"][0]
    if trial not in result["trials"]:
        raise ValueError("Choose a recorded evaluation trial")
    if result["kind"] != "dfki":
        from tools.vehicle_package import replay as verify
        return verify(output, result, trial)

    from shutil import copyfile
    fit.setup_environment()
    src, root = Path(result["source"]), output / "fit"
    fit.streams_for.cache_clear()
    if result["device"] == "cuda":
        from tools.gpu_calibration import check_freeze
        name = check_freeze(src, root)
    else:
        name = fit.check_freeze(src, root)
    if name != result["selected"]:
        raise ValueError("Selection changed")
    fingerprint = result.get("profile_sha256")
    if fingerprint is None and result["device"] == "cpu":
        # Early v1 runs kept the profile hash only in the checked training contract.
        fingerprint = json.loads((root / "contract.json").read_text())["profile_hashes"][name]
    if fit.cal.sha256(root / f"{name}.json") != fingerprint:
        raise ValueError("Selected profile changed")
    seeded = result["device"] == "cuda" or fit.grid()[name][1]
    with tempfile.TemporaryDirectory() as temp:
        folder = Path(temp)
        copyfile(root / f"{name}.json", folder / f"{name}.json")
        rows = fit.trial_windows(src, folder / "check", name, trial, seeded, "newton-mujoco", True)
        for row in rows:
            sub = Path(name) / trial / str(row["index"])
            for key in ("pressure.csv", "rates.csv", "attitude.csv"):
                if (fit.cal.sha256(folder / "check" / sub / key)
                        != fit.cal.sha256(root / "newton-mujoco-regression" / sub / key)):
                    raise ValueError(f"Replay mismatch: {sub / key}")
    return {"trial": trial, "windows": len(rows), "identical": True}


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
    if device != "cpu" and (device != "cuda" or info["kind"] != "dfki"):
        raise ValueError("CUDA requires the DFKI Standard6 preset. Use CPU for custom vehicles.")
    output.mkdir(parents=True, exist_ok=False)
    write_json(output / "inputs.json", info)
    if device == "cuda":
        from tools.gpu_calibration import evaluate
        report = evaluate(source, output / "fit", jobs)
        result = onboard_summary(output, report["selected"])
        for key in ("profile_sha256", "gpu_vehicle_steps_per_s", "gpu_steps", "worlds", "gpu_wall_s"):
            result[key] = report[key]
        info["warnings"].append(report["limitation"])
    elif info["kind"] == "dfki":
        result = onboard(source, output, jobs)
    else:
        from tools.vehicle_package import calibrate
        result = calibrate(source, output, info["kind"], jobs, evaluations, **options)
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
    replay_cli = commands.add_parser("replay")
    replay_cli.add_argument("output", type=Path)
    replay_cli.add_argument("--trial")
    opts = vars(parser.parse_args())
    command = opts.pop("action")
    try:
        if command == "inspect":
            report = inspect_source(opts.pop("source"), **opts)
            print(json.dumps(report, indent=2, allow_nan=False))
            if report["errors"]:
                raise SystemExit(1)
        elif command == "replay":
            print(json.dumps(replay(**opts), indent=2))
        else:
            build(**opts)
    except (OSError, KeyError, ValueError, TypeError, RuntimeError) as exc:
        parser.exit(1, f"Vehicle Lab: {exc}\n")


if __name__ == "__main__":
    main()
