"""Convert rigid vehicle geometry into the existing Real2Sim scene contract.

All positions and directions are expressed in the base-link FLU frame. A mesh
is displayed at its original shape while a conservative axis-aligned box is
used for collision. The box is not an estimate of submerged volume.
"""

from __future__ import annotations

import math
import re
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import trimesh
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation


def _source(root: Path, name: str) -> Path:
    root = root.resolve()
    model = (root / "model").resolve()
    path = (root / name).resolve()
    if (not isinstance(name, str) or Path(name).is_absolute() or not model.is_relative_to(root)
            or not path.is_relative_to(model) or not path.is_file()):
        raise ValueError(f"Expected an existing file under model/: {name}")
    return path


def _vector(value, length, name):
    try:
        result = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must have {length} finite numbers") from exc
    if result.shape != (length,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must have {length} finite numbers")
    return result


def _numbers(values):
    return " ".join(format(float(x), ".17g") for x in values)


def _origin(element):
    if element is None:
        return np.eye(4)
    try:
        xyz = _vector([float(x) for x in element.get("xyz", "0 0 0").split()], 3, "origin xyz")
        rpy = _vector([float(x) for x in element.get("rpy", "0 0 0").split()], 3, "origin rpy")
    except ValueError as exc:
        raise ValueError("Invalid URDF origin") from exc
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    result[:3, 3] = xyz
    return result


def _load_mesh(path: Path):
    loaded = trimesh.load(path, force="scene", process=False, skip_materials=True)
    if not isinstance(loaded, trimesh.Scene) or not loaded.geometry:
        raise ValueError(f"No geometry in {path}")
    mesh = loaded.to_geometry()
    if not isinstance(mesh, trimesh.Trimesh) or not len(mesh.faces) or not np.isfinite(mesh.vertices).all():
        raise ValueError(f"Invalid triangle mesh {path}")
    # STL duplicates shared vertices. Welding exact coordinates restores the
    # topology needed for a meaningful watertightness and volume check.
    mesh.merge_vertices()
    return mesh


def _urdf(root: Path, path: Path):
    doc = ET.parse(path).getroot()
    if doc.tag != "robot":
        raise ValueError("Expected a URDF robot")
    links = {el.get("name"): el for el in doc.findall("link")}
    if not links or None in links or len(links) != len(doc.findall("link")):
        raise ValueError("URDF link names must be unique")
    children = {}
    parents = {}
    for joint in doc.findall("joint"):
        if joint.get("type") != "fixed":
            raise ValueError("Only rigid URDFs with fixed joints are supported")
        parent, child = joint.find("parent"), joint.find("child")
        a, b = parent.get("link") if parent is not None else None, child.get("link") if child is not None else None
        if a not in links or b not in links or b in parents:
            raise ValueError("Invalid URDF fixed joint")
        children.setdefault(a, []).append((b, _origin(joint.find("origin"))))
        parents[b] = a
    starts = set(links) - set(parents)
    if len(starts) != 1:
        raise ValueError("URDF must have one connected root")
    transforms = {}
    def visit(name, transform):
        if name in transforms:
            raise ValueError("URDF joint cycle")
        transforms[name] = transform
        for child, relative in children.get(name, []):
            visit(child, transform @ relative)
    base = next(iter(starts))
    visit(base, np.eye(4))
    if len(transforms) != len(links):
        raise ValueError("URDF links must be connected")
    meshes = []
    for name, link in links.items():
        visuals = link.findall("visual")
        if not visuals:
            visuals = link.findall("collision")
        for visual in visuals:
            geometry = visual.find("geometry")
            if geometry is None or len(geometry) != 1:
                raise ValueError("URDF visual requires one geometry")
            shape = geometry[0]
            try:
                if shape.tag == "mesh":
                    filename = shape.get("filename", "")
                    if not filename or "://" in filename or Path(filename).is_absolute():
                        raise ValueError("Use relative URDF mesh paths under model/")
                    mesh_path = (path.parent / filename).resolve()
                    if not mesh_path.is_relative_to((root / "model").resolve()) or not mesh_path.is_file():
                        raise ValueError("URDF mesh must remain inside model/")
                    mesh = _load_mesh(mesh_path)
                    scale = _vector([float(x) for x in shape.get("scale", "1 1 1").split()], 3, "mesh scale")
                    if (scale <= 0).any():
                        raise ValueError("Mesh scale must be positive")
                    mesh.apply_scale(scale)
                elif shape.tag == "box":
                    size = _vector([float(x) for x in shape.get("size", "").split()], 3, "box size")
                    if (size <= 0).any():
                        raise ValueError("Box dimensions must be positive")
                    mesh = trimesh.creation.box(extents=size)
                elif shape.tag == "sphere":
                    radius = float(shape.get("radius", "nan"))
                    if not math.isfinite(radius) or radius <= 0:
                        raise ValueError("Sphere radius must be positive")
                    mesh = trimesh.creation.icosphere(subdivisions=2, radius=radius)
                elif shape.tag == "cylinder":
                    radius, height = float(shape.get("radius", "nan")), float(shape.get("length", "nan"))
                    if not math.isfinite(radius + height) or min(radius, height) <= 0:
                        raise ValueError("Cylinder dimensions must be positive")
                    mesh = trimesh.creation.cylinder(radius=radius, height=height, sections=32)
                else:
                    raise ValueError(f"Unsupported URDF shape: {shape.tag}")
            except (TypeError, ValueError) as exc:
                raise ValueError(f"Invalid geometry on URDF link {name}: {exc}") from exc
            mesh.apply_transform(transforms[name] @ _origin(visual.find("origin")))
            meshes.append(mesh)
    if not meshes:
        raise ValueError("URDF has no visual or collision geometry")
    body = None
    inertial = links[base].find("inertial")
    if len(links) == 1 and inertial is not None:
        m, tensor = inertial.find("mass"), inertial.find("inertia")
        if m is None or tensor is None:
            raise ValueError("URDF inertial requires mass and inertia")
        rotation = _origin(inertial.find("origin"))
        if not np.allclose(rotation[:3, :3], np.eye(3), atol=1e-10):
            raise ValueError("URDF inertial rotation is unsupported; provide body-aligned inertia")
        off = np.array([float(tensor.get(k, "nan")) for k in ("ixy", "ixz", "iyz")])
        if not np.isfinite(off).all() or not np.allclose(off, 0, atol=1e-12):
            raise ValueError("URDF off-diagonal inertia is unsupported")
        body = {"mass_kg": float(m.get("value", "nan")), "com_m": rotation[:3, 3].tolist(),
                "inertia_kg_m2": [float(tensor.get(k, "nan")) for k in ("ixx", "iyy", "izz")]}
    mesh = trimesh.util.concatenate(meshes)
    mesh.metadata["rigid_parts"] = len(meshes)
    return mesh, body


def _inspect(root: Path, spec: dict):
    if not isinstance(spec, dict) or not isinstance(spec.get("model"), str):
        raise ValueError("model path is required")
    path = _source(root, spec["model"])
    suffix = path.suffix.lower()
    if suffix in {".xml", ".mjcf"}:
        return path, suffix, None, None
    if suffix == ".urdf":
        mesh, body = _urdf(root.resolve(), path)
    elif suffix in {".stl", ".obj"}:
        if "scale_m" not in spec:
            raise ValueError("scale_m is required for STL and OBJ inputs")
        scale = float(spec["scale_m"])
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError("scale_m must be positive and finite")
        mesh, body = _load_mesh(path), None
        mesh.apply_scale(scale)
    else:
        raise ValueError("Supported model types are MJCF XML, URDF, STL and OBJ")
    if not np.isfinite(mesh.bounds).all() or np.any(mesh.extents <= 0):
        raise ValueError("Geometry must have finite nonzero 3D extent")
    return path, suffix, mesh, body


def preview_geometry(root: Path, spec: dict) -> dict:
    """Describe model bounds and closed-mesh volume without creating a vehicle."""
    path, suffix, mesh, body = _inspect(Path(root), spec)
    if suffix in {".xml", ".mjcf"}:
        # MJCF resolution, including XML includes, is verified during build.
        return {"format": "mjcf", "model": str(path), "bounds_m": None, "volume_m3": None,
                "physical": None, "diagnostics": ["MJCF dimensions are validated on build"]}
    closed = bool(mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0
                  and mesh.metadata.get("rigid_parts", 1) == 1)
    points = np.asarray(mesh.vertices)[:, :2]
    try:
        ring = ConvexHull(points).vertices
        if len(ring) > 160:
            ring = ring[np.linspace(0, len(ring), 160, endpoint=False, dtype=int)]
        outline = points[ring].tolist()
    except QhullError:
        outline = []
    return {"format": suffix[1:], "model": str(path), "bounds_m": mesh.bounds.tolist(),
            "top_outline_m": outline,
            "volume_m3": float(mesh.volume) if closed else None, "physical": body,
            "diagnostics": ["reported closed-surface volume is provisional and does not establish wetted volume",
                            "surface self-intersection is not checked",
                            "generated collision uses one axis-aligned bounding box"]}


def _body(value):
    if not isinstance(value, dict):
        raise ValueError("body mass_kg, com_m and inertia_kg_m2 are required")
    try:
        mass = float(value["mass_kg"])
        com = _vector(value["com_m"], 3, "com_m")
        inertia = _vector(value["inertia_kg_m2"], 3, "inertia_kg_m2")
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"Invalid body mass, COM or diagonal inertia: {exc}") from exc
    if not math.isfinite(mass) or mass <= 0 or (inertia <= 0).any() or 2 * max(inertia) > sum(inertia) + 1e-12:
        raise ValueError("Mass and inertia must be positive and satisfy the inertia triangle inequality")
    return {"mass_kg": mass, "com_m": com.tolist(), "inertia_kg_m2": inertia.tolist()}


def _validate_thrusters(items):
    if not isinstance(items, list) or not items:
        raise ValueError("thrusters must be a nonempty ordered array")
    seen = set()
    for item in items:
        if not isinstance(item, dict):
            raise ValueError("Each thruster must be an object")
        name = item.get("name")
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name) or name in seen:
            raise ValueError("Thruster names must be unique ASCII identifiers")
        seen.add(name)
        if item.get("kind") not in {"horizontal", "vertical"}:
            raise ValueError(f"Invalid kind for {name}")
        for key in ("pwm_sign", "forward_sign", "spin_sign"):
            if isinstance(item.get(key), bool) or item.get(key) not in (-1, 1):
                raise ValueError(f"{name}.{key} must be +1 or -1")
        pos = _vector(item.get("pos_m"), 3, f"{name}.pos_m")
        direction = _vector(item.get("direction"), 3, f"{name}.direction")
        norm = np.linalg.norm(direction)
        if not np.isclose(norm, 1, atol=1e-6):
            raise ValueError(f"{name}.direction must be a unit vector")
        yield name, pos, direction / norm


def _copy_model(source: Path, destination: Path, scene_dir: Path):
    source = source.resolve()
    references = []
    directories = []
    paths = list(source.rglob("*"))
    if any(path.is_symlink() for path in paths):
        raise ValueError("Model directories cannot contain symbolic links")
    for path in paths:
        if path.suffix.lower() in {".xml", ".mjcf"} and path.is_file():
            for element in ET.parse(path).iter():
                for key in ("file", "meshdir", "texturedir", "assetdir"):
                    value = element.get(key)
                    if value and (Path(value).is_absolute() or "://" in value
                                  or not (scene_dir / value).resolve().is_relative_to(source)):
                        raise ValueError(f"External MJCF path is not allowed: {value}")
                    if value:
                        (references if key == "file" else directories).append(value)
    for directory in directories:
        for reference in references:
            if not (scene_dir / directory / reference).resolve().is_relative_to(source):
                raise ValueError(f"External MJCF path is not allowed: {directory}/{reference}")
    shutil.copytree(source, destination)


def build_geometry(root: Path, spec: dict, destination: Path) -> dict:
    """Build a portable rigid MJCF and return physical and geometry diagnostics."""
    root, destination = Path(root).resolve(), Path(destination).resolve()
    path, suffix, mesh, urdf_body = _inspect(root, spec)
    if destination == root or destination.is_relative_to(root / "model") or root.is_relative_to(destination / "model"):
        raise ValueError("Output model directory must be separate from the input model")
    model_dir = destination / "model"
    if model_dir.exists():
        raise FileExistsError(model_dir)
    if suffix in {".xml", ".mjcf"}:
        _copy_model(root / "model", model_dir, path.parent)
        scene = model_dir / path.relative_to(root / "model")
        from real2sim_fit import _geometry
        if "body" in spec:
            raise ValueError("An existing MJCF defines its own body. Remove the body override")
        if "water" in spec:
            water = spec["water"]
            model = mujoco.MjModel.from_xml_path(str(scene))
            if not np.allclose(model.opt.gravity, [0, 0, -water["gravity_m_s2"]]) or not np.isclose(
                    model.opt.density, water["density_kg_m3"]):
                raise ValueError("MJCF density and gravity must match the water configuration")
        _, mass, inertia, com_frd = _geometry(scene, spec.get("thrusters", []))
        if not spec.get("thrusters"):
            raise ValueError("thrusters must be a nonempty ordered array")
        physical = {"mass_kg": mass, "inertia_kg_m2": inertia.tolist(),
                    "com_m": (com_frd * [1, -1, -1]).tolist()}
        return {"scene": scene.relative_to(destination).as_posix(), "physical": physical,
                "bounds_m": None, "volume_m3": None, "diagnostics": ["existing MJCF validated by fitter"]}
    physical = _body(spec.get("body") or urdf_body)
    thrusters = list(_validate_thrusters(spec.get("thrusters")))
    preview = preview_geometry(root, spec)
    water = spec.get("water", {"density_kg_m3": 1000., "gravity_m_s2": 9.80665})
    if not isinstance(water, dict):
        raise ValueError("water must be an object")
    try:
        density = float(water["density_kg_m3"])
        gravity = float(water["gravity_m_s2"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("water density_kg_m3 and gravity_m_s2 are required") from exc
    if not math.isfinite(density) or density <= 0 or not math.isfinite(gravity) or gravity <= 0:
        raise ValueError("Water density and gravity must be positive and finite")
    model_dir.mkdir(parents=True)
    mesh.export(model_dir / "vehicle.stl")
    doc = ET.Element("mujoco", model="imported_vehicle")
    ET.SubElement(doc, "compiler", angle="radian")
    ET.SubElement(doc, "option", timestep="0.0005", integrator="implicit", density=str(density),
                  viscosity="0.001", gravity=_numbers([0, 0, -gravity]))
    asset = ET.SubElement(doc, "asset")
    ET.SubElement(asset, "mesh", name="vehicle_visual", file="vehicle.stl")
    world = ET.SubElement(doc, "worldbody")
    ET.SubElement(world, "light", pos="0 0 1", dir="0 0 -1")
    ET.SubElement(world, "geom", name="pool_floor", type="plane", pos="0 0 -8", size="12 10 0.1")
    vehicle = ET.SubElement(world, "body", name="base_link", pos="0 0 -2")
    ET.SubElement(vehicle, "freejoint", name="world_joint")
    ET.SubElement(vehicle, "inertial", pos=_numbers(physical["com_m"]), mass=str(physical["mass_kg"]),
                  diaginertia=_numbers(physical["inertia_kg_m2"]))
    ET.SubElement(vehicle, "geom", name="vehicle_visual", type="mesh", mesh="vehicle_visual", contype="0", conaffinity="0")
    center = mesh.bounds.mean(axis=0)
    ET.SubElement(vehicle, "geom", name="vehicle_collision_box", type="box", pos=_numbers(center),
                  size=_numbers(mesh.extents / 2), rgba="0 0 0 0", mass="0")
    actuators = ET.SubElement(doc, "actuator")
    for name, pos, direction in thrusters:
        ET.SubElement(vehicle, "site", name="thr_" + name, pos=_numbers(pos), size="0.005")
        ET.SubElement(actuators, "motor", name=name, site="thr_" + name,
                      gear=_numbers([*direction, 0, 0, 0]), ctrllimited="true", ctrlrange="-1200 1200")
    scene = model_dir / "scene.xml"
    ET.ElementTree(doc).write(scene, encoding="utf-8", xml_declaration=True)
    from real2sim_fit import _geometry
    _geometry(scene, spec["thrusters"])
    return {"scene": scene.relative_to(destination).as_posix(), "physical": physical,
            "bounds_m": preview["bounds_m"], "volume_m3": preview["volume_m3"],
            "diagnostics": preview["diagnostics"]}
