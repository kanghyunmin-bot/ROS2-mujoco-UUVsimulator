"""Create an experimental BlueROV2 scene with CAD-derived open side collisions.

The side frame uses a conservative 10 mm surface sampling of material 03.
The 12 boxes approximate the frame surfaces. Optional guards leave the rotor
bores open. The source scenes stay unchanged.
"""
from __future__ import annotations

from functools import lru_cache
from tempfile import TemporaryDirectory
import hashlib
import json
from pathlib import Path
import shutil
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

ROOT = Path(__file__).resolve().parents[3]
ASSETS = ROOT / 'uuv_mujoco/assets/bluerov2_standard'
SCENES = ROOT / 'uuv_mujoco/scenes'
POOLS = ('bluerov2_research_pool_scene.xml', 'bluerov2_dfki_scene.xml')
PITCH = .01
XS = np.arange(-24, 23)
ZS = np.arange(-12, 15)


def _rectangles(occupied, count=6):
    """Cover observed side cells, penalizing uncovered holes more than overlap."""
    covered = np.zeros_like(occupied)
    rectangles = []
    for _ in range(count):
        score = 3 * (occupied & ~covered) - 5 * (~occupied) - .4 * covered
        integral = np.pad(score, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        best_score, best = 0., None
        for i in range(len(XS)):
            for j in range(i + 1, len(XS) + 1):
                partial = integral[j, 1:] - integral[i, 1:]
                values = partial[None, :] - np.r_[0., partial][:-1, None]
                values[np.triu_indices(len(ZS), 1)[::-1]] = -np.inf
                k, end = np.unravel_index(np.argmax(values), values.shape)
                if values[k, end] > best_score:
                    best_score, best = float(values[k, end]), (i, j, k, end + 1)
        if best is None:
            break
        i, j, k, end = best
        covered[i:j, k:end] = True
        rectangles.append((int(XS[i]), int(XS[j - 1]), int(ZS[k]), int(ZS[end - 1])))
    return rectangles, covered


def frame_geometry():
    """Build compact side frame boxes from the pinned BlueROV2 visual mesh."""
    path = ASSETS / 'body_material_03.obj'
    mesh = trimesh.load_mesh(path, process=False)
    mesh.apply_translation([0., 0., .0725])
    cells = np.rint(mesh.voxelized(PITCH).points / PITCH).astype(int)
    result = {}
    for side, label in ((1, 'port'), (-1, 'starboard')):
        selected = cells[cells[:, 1] * side >= 15]
        selected = selected[(selected[:, 0] >= XS[0]) & (selected[:, 0] <= XS[-1]) &
                            (selected[:, 2] >= ZS[0]) & (selected[:, 2] <= ZS[-1])]
        occupied = np.zeros((len(XS), len(ZS)), dtype=bool)
        occupied[selected[:, 0] - XS[0], selected[:, 2] - ZS[0]] = True
        boxes, covered = _rectangles(occupied)
        if len(boxes) != 6 or not occupied.any():
            raise ValueError('The BlueROV2 side mesh no longer matches the expected geometry')
        old = ((XS[:, None] >= -22) & (XS[:, None] <= 22) &
               (ZS[None, :] >= -10) & (ZS[None, :] <= 12))
        result[label] = dict(rectangles=boxes, observed_cells=int(occupied.sum()),
                             prior_covered=int((old & occupied).sum()),
                             prior_extra=int((old & ~occupied).sum()),
                             candidate_covered=int((covered & occupied).sum()),
                             candidate_extra=int((covered & ~occupied).sum()))
    return result


def shroud_geometry():
    """Return six rotor-centered open shrouds with clearance for the CAD propellers."""
    model = mujoco.MjModel.from_xml_path(str(SCENES / 'bluerov2_research_pool_scene.xml'))
    for handedness in ('cw', 'ccw'):
        propeller = trimesh.load_mesh(ASSETS / f'prop_{handedness}.obj', process=False)
        radius = np.max(np.linalg.norm(propeller.vertices[:, 1:3], axis=1))
        if not np.isfinite(radius) or radius >= .039:
            raise ValueError('The rotor mesh does not clear the proposed shrouds')
    names = ('yaw_rf', 'yaw_lf', 'yaw_rr', 'yaw_lr', 'ver_rf', 'ver_lf')
    result = []
    for name in names:
        site, motor = model.site('thr_' + name), model.actuator(name)
        axis = np.asarray(motor.gear[:3], dtype=float)
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, site.quat)
        axis = rotation.reshape(3, 3) @ axis
        norm = np.linalg.norm(axis)
        if not np.isfinite(norm) or norm < .5:
            raise ValueError(f'Invalid motor axis for {name}')
        axis /= norm
        radial = np.array([0., 0., 1.]) if abs(axis[2]) < .5 else np.array([1., 0., 0.])
        perpendicular = np.cross(axis, radial)
        for i, direction in enumerate((radial, perpendicular, -radial, -perpendicular)):
            tangent = np.cross(axis, direction)
            matrix = np.column_stack((axis, direction, tangent))
            quat = Rotation.from_matrix(matrix).as_quat(scalar_first=True)
            position = np.asarray(site.pos) - .008 * axis + .045 * direction
            result.append((f'cad_shroud_{name}_{i}', position, quat))
    return result


def _split_covers(body):
    """Fit four contact boxes to the upper covers outside the vertical motor wells."""
    skin = trimesh.load_mesh(ASSETS / "body_material_15.obj", process=False).vertices + [0., 0., .0725]
    for side, sign, motor in (("port", 1, "lf"), ("starboard", -1, "rf")):
        original = body.find(f"geom[@name='foam_{side}']")
        index = list(body).index(original)
        body.remove(original)
        well_x = float(body.find(f"site[@name='thr_ver_{motor}']").get('pos').split()[0])
        for direction, end in ((-1, "aft"), (1, "fore")):
            points = skin[(skin[:, 1] * sign > 0) & ((skin[:, 0] - well_x) * direction >= .05)]
            lower, upper = points.min(axis=0), points.max(axis=0)
            attrs = dict(original.attrib, name=f"cad_float_{side}_{end}",
                         pos=" ".join(f"{x:.9g}" for x in (lower + upper) / 2),
                         size=" ".join(f"{x:.9g}" for x in (upper - lower) / 2))
            body.insert(index, ET.Element("geom", attrs))


def generate(output: Path, *, shrouds=False):
    """Generate a standalone experimental scene, preserving the original assets."""
    output = output.resolve()
    source = (ROOT / 'uuv_mujoco').resolve()
    if output == source or output.is_relative_to(source):
        raise ValueError('Choose a new output outside the source assets and scenes')
    if output.exists():
        raise FileExistsError(output)
    geometry = frame_geometry()
    (output / 'scenes').mkdir(parents=True)
    shutil.copytree(SCENES / 'bluerov2', output / 'scenes/bluerov2')
    (output / 'assets').mkdir()
    shutil.copytree(ASSETS, output / 'assets/bluerov2_standard')
    for name in POOLS:
        shutil.copy2(SCENES / name, output / 'scenes')
    body_path = output / 'scenes/bluerov2/vehicle_body.xml'
    tree = ET.parse(body_path)
    body = tree.getroot()
    for sign, side in ((1, 'port'), (-1, 'starboard')):
        original = body.find(f"geom[@name='frame_{side}']")
        if original is None:
            raise ValueError(f'Missing frame_{side}')
        index = list(body).index(original)
        body.remove(original)
        for number, (xmin, xmax, zmin, zmax) in enumerate(geometry[side]['rectangles']):
            attrs = dict(original.attrib)
            attrs.update(name=f'cad_frame_{side}_{number}',
                         pos=f'{(xmin + xmax) * PITCH / 2:.6f} {sign * .16:.6f} {(zmin + zmax) * PITCH / 2:.6f}',
                         size=f'{(xmax - xmin + 1) * PITCH / 2:.6f} .015 {(zmax - zmin + 1) * PITCH / 2:.6f}')
            body.insert(index + number, ET.Element('geom', attrs))
    if shrouds:
        _split_covers(body)
        for name, position, quat in shroud_geometry():
            attrs = dict(name=name, type='box', size='.025 .006 .039', density='0',
                         friction='.35 .01 .001', priority='2', solref='.004 1',
                         solimp='.999 .9999 .0005 .5 2', condim='3', rgba='0 0 0 0', group='3',
                         pos=' '.join(f'{x:.9g}' for x in position),
                         quat=' '.join(f'{x:.9g}' for x in quat))
            body.insert(next(i for i, item in enumerate(body) if item.tag == 'body'), ET.Element('geom', attrs))
    tree.write(body_path, encoding='utf-8', xml_declaration=True)
    source_hash = hashlib.sha256((ASSETS / 'body_material_03.obj').read_bytes()).hexdigest()
    report = dict(source_mesh='body_material_03.obj', source_sha256=source_hash,
                  sample_pitch_m=PITCH, lateral_half_width_m=.015, frame_geoms=12,
                  shroud_geoms=24 if shrouds else 0, float_geoms=4 if shrouds else 2,
                  shroud_clearance_radius_m=.039 if shrouds else None,
                  shroud_size_m=[.025, .006, .039] if shrouds else None,
                  geometry=geometry,
                  limitation='Surface projection of one visual material. Local contact approximation only; '
                             'does not model mass, buoyancy or fluid flow. Optional four-piece guards are approximate.')
    (output / 'collision-report.json').write_text(json.dumps(report, indent=2) + '\n')
    return output / 'scenes/bluerov2_research_pool_scene.xml'


def _body_key(body):
    """Validate base-link mass [kg], center [m] and aligned principal inertia [kg m^2]."""
    if body is None:
        return None
    if not isinstance(body, dict) or set(body) != {"mass_kg", "com_m", "inertia_kg_m2"}:
        raise ValueError("cad_body requires mass_kg, com_m and inertia_kg_m2")
    mass, com, inertia = body["mass_kg"], body["com_m"], body["inertia_kg_m2"]
    if not all(isinstance(v, (tuple, list)) and len(v) == 3 for v in (com, inertia)):
        raise ValueError("cad_body requires three COM and three inertia components")
    if not all(type(x) in (int, float) and np.isfinite(x) for x in (mass, *com, *inertia)):
        raise ValueError("cad_body requires finite numerical values")
    if mass <= 0 or min(inertia) <= 0 or 2 * max(inertia) > sum(inertia):
        raise ValueError("cad_body requires positive mass and physical principal moments")
    return mass, tuple(com), tuple(inertia)


@lru_cache(maxsize=8)
def _cad_pool(body_key):
    # Both MuJoCo and Newton read the scene by path, at distinct setup stages.
    # A different mass specification must never modify a cached stock scene.
    folder = TemporaryDirectory(prefix="uuv-blue-")
    scene = generate(Path(folder.name) / "pool", shrouds=True)
    if body_key is not None:
        mass, com, inertia = body_key
        path = scene.parent / "bluerov2/vehicle_body.xml"
        tree = ET.parse(path)
        inertial = tree.getroot().find("inertial")
        inertial.set("mass", str(mass))
        inertial.set("pos", " ".join(map(str, com)))
        inertial.set("diaginertia", " ".join(map(str, inertia)))
        tree.write(path, encoding="utf-8", xml_declaration=True)
    return folder, scene


def resolve_cad_scene(path, *, cad_body=None):
    """Use the same contacts in the stock research and DFKI pools, preserving custom scenes."""
    source = Path(path).resolve()
    if source.parent != SCENES or source.name not in POOLS:
        if cad_body is not None:
            raise ValueError("cad_body requires a bundled BlueROV2 pool")
        return path
    return str(_cad_pool(_body_key(cad_body))[1].with_name(source.name))
