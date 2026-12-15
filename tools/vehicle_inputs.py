"""Read a local Real2Sim import description without touching the source files."""
from __future__ import annotations

import json
import math
from pathlib import Path

from tools import calibrate_horizons as cal

from real2sim_auto import SLUG, package_file, read_package
from real2sim_scene import _sensor_config
from sim.runtime.vehicle_manifest import parse_thrusters

EDITABLE = {"scale_m", "body", "thrusters", "sensors", "topics", "water", "velocity_frame"}
WATER = ("surface_pressure_pa", "density_kg_m3", "gravity_m_s2")


def positive(x):
    return type(x) in (int, float) and math.isfinite(x) and x > 0


def vector(x):
    return (isinstance(x, list) and len(x) == 3
            and all(type(v) in (int, float) and math.isfinite(v) for v in x))


def bag_path(root, spec, trial):
    relative = spec.get("bags", {}).get(trial, f"bags/{trial}")
    path = (root / relative).resolve()
    if (Path(relative).is_absolute() or root not in path.parents
            or not (path.is_dir() or (path.is_file() and path.suffix.lower() in (".db3", ".mcap")))):
        raise ValueError(f"Expected a local bag directory, .db3 or .mcap for {trial}")
    return path


def read_spec(root, overrides=None, mapping=None):
    spec = json.loads(package_file(root, "import.json").read_text(encoding="utf-8"))
    if not isinstance(spec, dict) or not isinstance(overrides or {}, dict):
        raise ValueError("Expected an import description and overrides as JSON objects")
    if set(overrides or {}) - EDITABLE:
        raise ValueError(f"Only these fields can be overridden: {sorted(EDITABLE)}")
    spec.update(overrides or {})
    if not isinstance(spec.get("topics", {}), dict) or not isinstance(mapping or {}, dict):
        raise ValueError("Topic mapping must be an object")
    spec["topics"] = {**spec.get("topics", {}), **(mapping or {})}
    return spec


def _validate(root, spec, report):
    errors = report["errors"]
    if spec.get("version") != 1 or not SLUG.fullmatch(spec.get("name", "")):
        errors.append("Use version 1 and a vehicle name with letters, numbers, '_' or '-'")
    if spec.get("frame") != "FLU":
        errors.append("Use a forward, left, up body frame (frame=FLU)")
    if spec.get("velocity_frame") not in ("body_flu", "body_frd"):
        errors.append("Declare velocity_frame as body_flu or body_frd at the base origin")
    if not all(positive(spec.get("water", {}).get(k)) for k in WATER):
        errors.append("Supply positive water fields: " + ", ".join(WATER))
    for key in ("model", "profile_file", "thruster_perf_file"):
        try:
            path = package_file(root, spec.get(key, ""))
            if key == "model" and root / "model" not in path.parents:
                errors.append("Put the vehicle geometry under model/")
        except ValueError as exc:
            errors.append(f"{key}: {exc}")
    if not spec.get("base_profile"):
        errors.append("Supply the base_profile name")
    fmt = Path(spec.get("model", "")).suffix.lower()
    if fmt not in (".stl", ".obj", ".urdf", ".xml", ".mjcf"):
        errors.append("Expected STL, OBJ, URDF or MJCF geometry")
    if fmt in (".mjcf", ".xml") and "body" in spec:
        errors.append("Edit the MJCF body directly. A separate body override would conflict with the model")
    if fmt in (".obj", ".stl"):
        if not positive(spec.get("scale_m")):
            errors.append("Supply scale_m in metres per mesh unit")
    elif "scale_m" in spec:
        errors.append("Use scale_m only with raw STL or OBJ meshes")
    if fmt in (".obj", ".stl") or "body" in spec:
        body = spec.get("body", {})
        inertia = body.get("inertia_kg_m2")
        if not positive(body.get("mass_kg")) or not vector(body.get("com_m")):
            errors.append("Supply body.mass_kg and body.com_m in the FLU frame")
        if (not vector(inertia) or not all(positive(v) for v in inertia)
                or max(inertia) * 2 > sum(inertia) + 1e-12):
            errors.append("Supply three positive physical principal moments in inertia_kg_m2")
    try:
        parse_thrusters(spec)
        for i, item in enumerate(spec["thrusters"], 1):
            if not SLUG.fullmatch(item["name"]) or any(
                    field not in item for field in ("pwm_sign", "spin_sign", "forward_sign")):
                errors.append(f"Channel {i} requires a valid name and explicit pwm_sign, forward_sign, spin_sign")
            if fmt not in (".xml", ".mjcf"):
                direction = item.get("direction")
                if not (vector(item.get("pos_m")) and vector(direction) and math.isclose(
                        math.hypot(*direction), 1., abs_tol=1e-6)):
                    errors.append(f"Channel {i} needs pos_m and a unit FLU direction")
        sensors = _sensor_config(spec.get("sensors", {}))
        if "pressure" not in sensors:
            errors.append("Specify the pressure sensor mount for pressure-referenced depth")
    except ValueError as exc:
        errors.append(str(exc))
    if any(not isinstance(spec.get(k), list) or not spec[k] for k in ("train", "holdout")):
        errors.append("Declare separate nonempty train and holdout arrays for calibration")
        return
    paths = set()
    for trial in spec["train"] + spec["holdout"]:
        if not isinstance(trial, str) or not SLUG.fullmatch(trial):
            errors.append(f"Invalid trial name {trial}")
            continue
        try:
            path = bag_path(root, spec, trial)
            if path in paths:
                errors.append(f"Repeated trial or source bag: {trial}")
            paths.add(path)
        except ValueError as exc:
            errors.append(str(exc))


def inspect_source(root: Path, overrides=None, mapping=None, *, details=True):
    """Distinguish prepared packages, recorded Standard6 trials and new imports."""
    root = root.resolve()
    report = dict(name=root.name, errors=[], warnings=[], settings={}, provenance={},
                  mapping={}, geometry={}, bags=[], thrusters=[], sensors={}, train=[], holdout=[])
    if (root / "import.json").is_file():
        spec = read_spec(root, overrides, mapping)
        report.update(kind="import", model=spec.get("model", ""), mapping=spec["topics"])
        for key in EDITABLE:
            if key in spec:
                report["settings"][key] = spec[key]
            report["provenance"][key] = ("override" if key in (overrides or {}) or (key == "topics" and mapping)
                                          else "supplied" if key in spec else "missing")
        if "body" not in spec and Path(report["model"]).suffix.lower() in (".xml", ".urdf", ".mjcf"):
            report["provenance"]["body"] = "model"
        _validate(root, spec, report)
    elif overrides or mapping:
        raise ValueError("Overrides require an import.json project")
    elif (root / "vehicle.json").is_file():
        spec = read_package(root)[0]
        report.update(kind="package", model=spec["scene"])
    elif all((root / t / "source.json").is_file() for t in (*cal.TRAINING, *cal.EVALUATION)):
        report.update(kind="dfki", model="bluerov2_dfki_scene.xml", name="BlueROV2",
                      train=list(cal.TRAINING), holdout=list(cal.EVALUATION))
        report["warnings"].append("Onboard preset. No measured linear velocity. Regression trials are reused.")
        if details:
            from tools.refit_heave import provenance
            provenance(root)
            _inspect_bags(root, None, report)
        return report
    else:
        raise ValueError("Choose a folder with import.json, a prepared vehicle.json or nine DFKI onboard bags")
    for key in ("name", "train", "holdout", "thrusters", "sensors"):
        if key in spec:
            report[key] = spec[key]
    if details and report["kind"] == "import":
        from import_geometry import preview_geometry
        if spec.get("synthetic"):
            report["warnings"].append("Synthetic example. These logs do not measure a real vehicle.")
        try:
            geometry = preview_geometry(root, spec)
            report["geometry"] = geometry
            if "body" in spec:
                geometry["physical"] = spec["body"]
            if geometry["format"] == "urdf" and not geometry["physical"]:
                report["errors"].append("Supply aggregate body data for this rigid URDF")
            report["warnings"].extend(geometry["diagnostics"])
        except (ValueError, OSError) as exc:
            report["errors"].append(str(exc))
        if not report["errors"]:
            _inspect_bags(root, spec, report)
    return report


def _inspect_bags(root, spec, report):
    from import_bags import inspect_bag

    for trial in report["train"] + report["holdout"]:
        path = bag_path(root, spec, trial) if spec else root / trial
        info = inspect_bag(path)
        report["bags"].append(dict(info, trial=trial))
        for role, choices in info["candidates"].items():
            if not spec and role == "velocity":
                continue
            explicit = report["mapping"].get(role)
            if not (explicit in choices if explicit else len(choices) == 1):
                report["errors"].append(f"{trial}: need one {role} topic. Available: {choices}")


def convert_trials(root, spec, target):
    """Convert to the unmodified v1 fitter inputs, rejecting repeated measurements."""
    from import_bags import import_trial
    from real2sim_auto import validate_trial

    seen = set()
    for role in ("train", "holdout"):
        for name in spec[role]:
            folder = target / name
            import_trial(bag_path(root, spec, name), folder, mapping=spec["topics"],
                         motor_count=len(spec["thrusters"]), velocity_frame=spec["velocity_frame"],
                         pressure_pos_m=spec["sensors"]["pressure"]["pos_m"],
                         **{key: spec["water"][key] for key in WATER})
            entry = validate_trial(folder, len(spec["thrusters"]), 3.1 if role == "train" else 1.)
            if entry["measured_sha256"] in seen:
                raise ValueError(f"Duplicate measurements for trial {name}")
            seen.add(entry["measured_sha256"])
