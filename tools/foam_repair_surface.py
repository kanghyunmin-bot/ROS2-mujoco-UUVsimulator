"""Export a conservative Standard6 collision-proxy surface for CFD inspection.

The source MJCF is unchanged. This candidate does not fill the open frame and
must be inspected for overlaps and missing physical exterior components.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import mujoco as mj
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.audit_foam_surface import audit

SCENE = ROOT / 'uuv_mujoco/scenes/bluerov2_research_pool_scene.xml'
BODY = ROOT / 'uuv_mujoco/scenes/bluerov2/vehicle_body.xml'
TUBES = {
    'electronics': ('electronics_enclosure', 'electronics_enclosure_cap_front', 'electronics_enclosure_cap_rear'),
    'battery': ('battery_enclosure', 'battery_enclosure_cap_front', 'battery_enclosure_cap_rear'),
}
BOXES = ('frame_port', 'frame_starboard', 'foam_port', 'foam_starboard')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rotation(model, geom_id):
    matrix = np.empty(9)
    mj.mju_quat2Mat(matrix, model.geom_quat[geom_id])
    return matrix.reshape(3, 3)


def ids_for(model, names, kind):
    hull = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'base_link')
    ids = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, n) for n in names]
    if hull < 0 or any(i < 0 or model.geom_bodyid[i] != hull or model.geom_type[i] != kind for i in ids):
        raise ValueError('Each named proxy must be the expected body-fixed primitive')
    return ids


def merged_cylinder(model, names, sections):
    """Fuse only collinear touching equal-radius cylinders into one tube."""
    ids = ids_for(model, names, mj.mjtGeom.mjGEOM_CYLINDER)
    base = ids[0]
    center, radius = model.geom_pos[base], float(model.geom_size[base, 0])
    basis = rotation(model, base)
    axis = basis[:, 2]
    intervals = []
    tolerance = 1.e-7
    for i in ids:
        r = rotation(model, i)
        rel = model.geom_pos[i] - center
        along = float(np.dot(rel, axis))
        if (not np.allclose(r, basis, atol=tolerance, rtol=0.)
                or abs(model.geom_size[i, 0] - radius) > tolerance
                or np.linalg.norm(rel - along*axis) > tolerance):
            raise ValueError('Tube pieces must share radius and axis')
        half = model.geom_size[i, 1]
        intervals.append((along-half, along+half))
    intervals.sort()
    low, high = intervals[0]
    for start, end in intervals[1:]:
        if abs(start - high) > tolerance:
            raise ValueError('Tube pieces must touch without gaps or overlaps')
        high = end
    transform = np.eye(4)
    transform[:3,:3] = basis
    transform[:3,3] = center + axis*(low+high)/2
    return trimesh.creation.cylinder(radius=radius, height=high-low, sections=sections, transform=transform)


def union_axis_boxes(a, b):
    """Compute the exact boundary of two axis-aligned boxes on their plane grid."""
    for mesh in (a, b):
        if not all(np.all(np.isclose(mesh.vertices[:,k], mesh.bounds[0,k], atol=1.e-12, rtol=0.) |
                          np.isclose(mesh.vertices[:,k], mesh.bounds[1,k], atol=1.e-12, rtol=0.)) for k in range(3)):
            raise ValueError('Exact box union requires axis-aligned primitives')
    bounds = (a.bounds, b.bounds)
    coordinates = [np.unique([bounds[0][0,k],bounds[0][1,k],bounds[1][0,k],bounds[1][1,k]])
                   for k in range(3)]
    shape = tuple(len(x)-1 for x in coordinates)
    occupancy = np.zeros(shape,dtype=bool)
    for index in np.ndindex(shape):
        p = np.array([(coordinates[k][i]+coordinates[k][i+1])/2 for k,i in enumerate(index)])
        occupancy[index] = any(np.all((box[0] < p) & (p < box[1])) for box in bounds)
    vertices, faces = [], []
    for index in np.ndindex(shape):
        if not occupancy[index]:
            continue
        for axis in range(3):
            for side in (-1,1):
                neighbor = list(index)
                neighbor[axis] += side
                if all(0 <= neighbor[k] < shape[k] for k in range(3)) and occupancy[tuple(neighbor)]:
                    continue
                other = [k for k in range(3) if k != axis]
                points = []
                for x,y in ((0,0),(1,0),(1,1),(0,1)):
                    p = [0.,0.,0.]
                    p[axis] = coordinates[axis][index[axis]+int(side > 0)]
                    p[other[0]] = coordinates[other[0]][index[other[0]]+x]
                    p[other[1]] = coordinates[other[1]][index[other[1]]+y]
                    points.append(p)
                points = np.array(points)
                if np.cross(points[1]-points[0],points[2]-points[0])[axis]*side < 0:
                    points = points[[0,3,2,1]]
                base = len(vertices)
                vertices.extend(points)
                faces.extend(((base,base+1,base+2),(base,base+2,base+3)))
    vertices, inverse = np.unique(np.asarray(vertices),axis=0,return_inverse=True)
    return trimesh.Trimesh(vertices=vertices,faces=inverse[np.asarray(faces)],process=False)


def components(model, sections, union_rails=False):
    if not isinstance(sections, int) or isinstance(sections, bool) or not 8 <= sections <= 256:
        raise ValueError('sections must be an integer between 8 and 256')
    result = {name: merged_cylinder(model, names, sections) for name, names in TUBES.items()}
    for name, idx in zip(BOXES, ids_for(model, BOXES, mj.mjtGeom.mjGEOM_BOX), strict=True):
        transform = np.eye(4)
        transform[:3,:3] = rotation(model, idx)
        transform[:3,3] = model.geom_pos[idx]
        result[name] = trimesh.creation.box(extents=2*model.geom_size[idx], transform=transform)
    if union_rails:
        for side in ('port','starboard'):
            result['frame_foam_'+side] = union_axis_boxes(result.pop('frame_'+side),result.pop('foam_'+side))
    return result


def candidate(output, sections=32, union_rails=False):
    model = mj.MjModel.from_xml_path(str(SCENE))
    solids = components(model, sections, union_rails=union_rails)
    out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    rows = []
    for name, mesh in solids.items():
        path = out / f'{name}.stl'
        path.write_bytes(trimesh.exchange.stl.export_stl(mesh))
        stored = trimesh.load_mesh(path, process=False)
        rows.append(dict(name=name, path=path.name, sha256=sha(path), bounds_m=stored.bounds.tolist(),
                         topology=audit(stored.vertices, stored.faces)))
    combined = trimesh.util.concatenate(list(solids.values()))
    joined = out/'candidate.stl'
    joined.write_bytes(trimesh.exchange.stl.export_stl(combined))
    stored = trimesh.load_mesh(joined, process=False)
    possible = []
    for i, left in enumerate(rows):
        for right in rows[i+1:]:
            a, b = np.asarray(left['bounds_m']), np.asarray(right['bounds_m'])
            if np.all(np.minimum(a[1],b[1]) > np.maximum(a[0],b[0])):
                possible.append([left['name'], right['name']])
    git = lambda *args: subprocess.check_output(['git','-C',str(ROOT),*args],text=True).strip()
    report = dict(created_utc=datetime.now(timezone.utc).isoformat(), revision=git('rev-parse','HEAD'),
                  working_tree_status=git('status','--short'), scene_sha256=sha(SCENE), body_sha256=sha(BODY),
                  tool_sha256=sha(Path(__file__).resolve()), audit_sha256=sha(ROOT/'tools/audit_foam_surface.py'),
                  output_sha256=sha(joined), cylinder_sections=sections, frame='base_link body frame', units='m',
                  rail_foam_union=union_rails,
                  cylinder_fusion='Each tube and matching end caps merged only after axis, radius and touching checks.',
                  components=rows, combined=audit(stored.vertices,stored.faces), possible_aabb_overlaps=possible,
                  limitations=['Collision primitives are approximations, not measured wetted CAD.',
                               'Propulsors, sensors, cables and many frame details are omitted.',
                               'No global closure or vertex snapping was used. When selected, each rail/foam box pair is unioned exactly.',
                               'Intersecting component surfaces make the combined candidate unsuitable for a fluid mesh until resolved.',
                               'AABB overlap flags are conservative and do not prove a surface intersection.',
                               'Closure does not establish physical fidelity, mesh quality or grid convergence.'])
    (out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:report[k] for k in ('output_sha256','combined','possible_aabb_overlaps')},indent=2))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--sections',type=int,default=32)
    parser.add_argument('--union-rails',action='store_true',help='Exactly union each rail with its touching foam box')
    args = parser.parse_args()
    candidate(args.output,args.sections,union_rails=args.union_rails)


if __name__ == '__main__':
    main()
