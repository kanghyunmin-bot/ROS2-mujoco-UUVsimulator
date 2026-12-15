"""Create a reviewable local import description from a model and ROS 2 bags.

The output is a new directory. The generator never invents mass, inertia,
mounts, motor signs, water conditions or a train/holdout assignment.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
from xml.etree import ElementTree as ET

from tools.vehicle_inputs import inspect_source, read_spec

from import_bags import ROLE_TYPES, inspect_bag
from import_geometry import preview_geometry
from real2sim_auto import SLUG, package_file, write_json

FIELDS = ("name", "model", "frame", "scale_m", "body", "thrusters", "sensors", "water", "profile_file",
          "base_profile", "thruster_perf_file", "velocity_frame", "train", "holdout", "topics")


def _assignments(values):
    result = {}
    for value in values:
        name, sep, path = value.partition("=")
        if not sep or not SLUG.fullmatch(name) or not path or name in result:
            raise ValueError("Trial arguments must be unique NAME=PATH pairs")
        result[name] = Path(path)
    return result


def _model_files(model):
    """Resolve referenced assets inside the model directory without following links."""
    root = model.parent.resolve()
    pending = [model]
    files = set()

    def safe(base, reference):
        name = Path(reference)
        if name.is_absolute() or "://" in reference:
            raise ValueError(f"Model reference must be local: {reference}")
        raw = base / name
        resolved = raw.resolve()
        if not resolved.is_relative_to(root):
            raise ValueError(f"Model reference is outside the model directory: {reference}")
        # Inspect every lexical component, including a symlink later followed by '..'.
        cursor = base
        for part in name.parts:
            cursor = cursor / part
            if cursor.is_symlink():
                raise ValueError(f"Model reference cannot contain symbolic links: {reference}")
        if not resolved.is_file():
            raise ValueError(f"Model asset does not exist: {reference}")
        return resolved

    while pending:
        source = pending.pop()
        if source in files:
            continue
        files.add(source)
        suffix = source.suffix.lower()
        if suffix not in (".urdf", ".xml", ".mjcf"):
            continue
        try:
            tree = ET.parse(source).getroot()
        except ET.ParseError as exc:
            raise ValueError(f"Invalid model XML: {source.name}") from exc
        compiler = tree.find("compiler")
        directories = {k: compiler.get(k, "") if compiler is not None else ""
                       for k in ("assetdir", "meshdir", "texturedir")}
        for element in tree.iter():
            if suffix == ".urdf":
                reference = element.get("filename") if element.tag == "mesh" else None
                prefix = ""
            else:
                reference = element.get("file")
                if element.tag == "include":
                    prefix = ""
                elif element.tag == "mesh":
                    prefix = directories["meshdir"] or directories["assetdir"]
                elif element.tag == "texture":
                    prefix = directories["texturedir"] or directories["assetdir"]
                else:
                    prefix = directories["assetdir"]
            if reference:
                pending.append(safe(source.parent, str(Path(prefix) / reference)))
    return sorted(files)


def _bag_files(folder: Path) -> list[Path]:
    """Use the same metadata and flat storage names as the ROS 2 directory reader."""
    from ruamel.yaml import YAML
    from ruamel.yaml.error import YAMLError

    metadata = folder / "metadata.yaml"
    if metadata.is_symlink():
        raise ValueError("Bag metadata cannot be a symbolic link")
    try:
        info = YAML(typ="safe").load(metadata.read_text())["rosbag2_bagfile_information"]
        paths = info["relative_file_paths"]
    except (KeyError, TypeError, YAMLError) as exc:
        raise ValueError("Invalid ROS 2 bag metadata") from exc
    if not isinstance(paths, list) or not paths:
        raise ValueError("Expected ROS 2 storage file names")
    files = [metadata]
    for entry in paths:
        if not isinstance(entry, str) or not Path(entry).name:
            raise ValueError("Invalid ROS 2 storage file name")
        storage = folder / Path(entry).name
        if storage.is_symlink() or not storage.is_file():
            raise ValueError("Bag storage file is missing or a symbolic link")
        files.append(storage)
    return files


def create(model, output, *, name, train=None, holdout=None, scale_m=None, frame=None, template=None):
    """Copy source inputs and write an inspectable draft and provenance report.

    A template is a user-selected import.json. Its physical values still require
    review for the new model. Topics are inferred only when all provided bags
    have the same unique topic for a role.
    """
    model = Path(model).absolute()
    if any(part.is_symlink() for part in (model, *model.parents)):
        raise ValueError("Model path cannot contain symbolic links")
    model, output = model.resolve(), Path(output).resolve()
    if not model.is_file() or model.suffix.lower() not in (".stl", ".obj", ".urdf", ".xml", ".mjcf"):
        raise ValueError("Model must be an existing STL, OBJ, URDF or MJCF file")
    if not isinstance(name, str) or not SLUG.fullmatch(name):
        raise ValueError("Name must contain letters, digits, underscores or hyphens")
    if frame not in (None, "FLU"):
        raise ValueError("Frame must be FLU")
    if scale_m is not None and model.suffix.lower() not in (".stl", ".obj"):
        raise ValueError("Scale applies only to STL or OBJ")
    if scale_m is not None and (not isinstance(scale_m, (int, float)) or isinstance(scale_m, bool)
                                or not 0 < scale_m < float("inf")):
        raise ValueError("Scale must be positive and finite")
    train, holdout = dict(train or {}), dict(holdout or {})
    if set(train) & set(holdout):
        raise ValueError("Training and holdout trial names must be distinct")
    bags = {k: Path(v).resolve() for k, v in {**train, **holdout}.items()}
    if any(not isinstance(k, str) or not SLUG.fullmatch(k) for k in bags):
        raise ValueError("Each trial name must contain letters, digits, underscores or hyphens")
    if len(set(bags.values())) != len(bags):
        raise ValueError("Each trial requires a distinct bag")
    for path in bags.values():
        if not (path.is_dir() or (path.is_file() and path.suffix.lower() in (".db3", ".mcap"))):
            raise ValueError(f"Expected a ROS 2 bag directory, .db3 or .mcap: {path}")
    sources = [model.parent, *bags.values()]
    if template is not None:
        template = Path(template).resolve()
        if template.name != "import.json" or not template.is_file():
            raise ValueError("Template must be an existing import.json")
        sources.append(template.parent)
    if any(output == p or output.is_relative_to(p) for p in sources):
        raise ValueError("Choose an output directory outside all source directories")
    if output.exists():
        raise FileExistsError(output)

    spec = {"version": 1, "name": name, "model": "model/" + model.name,
            "train": list(train), "holdout": list(holdout)}
    provenance = {key: "missing" for key in FIELDS}
    provenance.update(name="supplied", model="supplied", train="supplied" if train else "missing",
                      holdout="supplied" if holdout else "missing")
    template_spec = read_spec(template.parent) if template else {}
    reusable = ("frame", "body", "thrusters", "sensors", "water", "profile_file", "base_profile",
                "thruster_perf_file", "velocity_frame", "synthetic")
    for key in reusable:
        if key in template_spec and not (key == "body" and model.suffix.lower() in (".xml", ".mjcf")):
            spec[key] = template_spec[key]
            if key in provenance:
                provenance[key] = "template"
    if frame is not None:
        spec["frame"] = frame
        provenance["frame"] = "supplied"
    if scale_m is not None:
        spec["scale_m"] = scale_m
        provenance["scale_m"] = "supplied"
    elif model.suffix.lower() in (".stl", ".obj") and "scale_m" in template_spec:
        spec["scale_m"] = template_spec["scale_m"]
        provenance["scale_m"] = "template"

    model_files = _model_files(model)
    # All paths are resolved and all ROS bag metadata is read before writing.
    bag_files = {key: _bag_files(path) for key, path in bags.items() if path.is_dir()}
    bag_details = {key: inspect_bag(path) for key, path in bags.items()}
    candidates = {}
    for role in ROLE_TYPES:
        names = [item["candidates"][role] for item in bag_details.values()]
        if names and all(len(n) == 1 and n == names[0] for n in names):
            candidates[role] = names[0][0]
    template_topics = template_spec.get("topics", {})
    if not isinstance(template_topics, dict) or set(template_topics) - set(ROLE_TYPES):
        raise ValueError("Template topic mapping contains an unknown role")
    spec["topics"] = {**candidates, **template_topics}
    provenance["topics"] = "template and derived" if template_topics else "derived" if candidates else "missing"
    files = {key: package_file(template.parent, spec[key]) for key in ("profile_file", "thruster_perf_file")
             if key in spec}
    output.mkdir(parents=True)
    for source in model_files:
        target = output / "model" / source.relative_to(model.parent)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)
    if files:
        (output / "config").mkdir()
        for key, source in files.items():
            target = "profiles.json" if key == "profile_file" else "thrusters.json"
            shutil.copy2(source, output / "config" / target)
            spec[key] = "config/" + target
    if bags:
        (output / "bags").mkdir()
        spec["bags"] = {}
        for key, source in bags.items():
            target = output / "bags" / key
            if source.is_dir():
                target.mkdir()
                for storage in bag_files[key]:
                    shutil.copy2(storage, target / storage.name)
            else:
                target = target.with_suffix(source.suffix)
                shutil.copy2(source, target)
            spec["bags"][key] = target.relative_to(output).as_posix()
    write_json(output / "import.json", spec)
    geometry = None
    try:
        geometry = preview_geometry(output, spec)
        if geometry.get("physical") and "body" not in spec:
            provenance["body"] = "derived from URDF"
        elif geometry["format"] == "mjcf":
            provenance["body"] = "model"
    except (ValueError, OSError) as exc:
        geometry_error = str(exc)
    else:
        geometry_error = None
    inspection = inspect_source(output, details=True)
    report = dict(version=1, ready=not inspection["errors"], provenance=provenance, geometry=geometry,
                  geometry_error=geometry_error, bags=bag_details, errors=inspection["errors"],
                  warnings=inspection["warnings"])
    if template:
        report["warnings"].append("Template settings were supplied for review. Confirm that they match the new vehicle.")
    write_json(output / "draft-report.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--train", action="append", default=[], metavar="NAME=PATH")
    parser.add_argument("--holdout", action="append", default=[], metavar="NAME=PATH")
    parser.add_argument("--scale-m", type=float)
    parser.add_argument("--frame", choices=("FLU",))
    parser.add_argument("--template", type=Path)
    args = parser.parse_args()
    try:
        report = create(args.model, args.output, name=args.name, train=_assignments(args.train),
                        holdout=_assignments(args.holdout), scale_m=args.scale_m, frame=args.frame,
                        template=args.template)
        print(json.dumps(report, indent=2, allow_nan=False))
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"Vehicle draft: {exc}\n")


if __name__ == "__main__":
    main()
