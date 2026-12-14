"""Export and inspect a fixed candidate wetted surface for OpenFOAM.

The visual meshes are a candidate only. No filling, sealing, Boolean union,
repair or inference of displaced volume is performed.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
import trimesh


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "uuv_mujoco/assets/bluerov2_standard"


def sha256(path):
    """Return a digest of a file's bytes."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def audit(vertices, faces):
    """Count exact-coordinate topological defects without changing triangles.

    Vertices at exactly equal coordinates are identified for the topology
    analysis only. This removes OBJ indexing seams without closing gaps. A
    surface intersection or overlapping shells cannot be detected here.
    """
    vertices = np.asarray(vertices, dtype=np.float64)
    faces = np.asarray(faces, dtype=np.int64)
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices)
            or faces.ndim != 2 or faces.shape[1] != 3 or not len(faces)
            or not np.isfinite(vertices).all() or (faces < 0).any()
            or (faces >= len(vertices)).any()):
        raise ValueError("expected finite vertices and valid triangular faces")
    points, inverse = np.unique(vertices, axis=0, return_inverse=True)
    tri = inverse[faces]
    unique_faces, multiplicity = np.unique(np.sort(tri, axis=1), axis=0, return_counts=True)
    del unique_faces
    coords = points[tri]
    cross = np.cross(coords[:, 1] - coords[:, 0], coords[:, 2] - coords[:, 0])
    twice_area = np.linalg.norm(cross, axis=1)
    directed = np.concatenate((tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]))
    canonical = np.sort(directed, axis=1)
    edges, indices, counts = np.unique(canonical, axis=0, return_inverse=True, return_counts=True)
    directions = np.where(directed[:, 0] < directed[:, 1], 1, -1)
    orientation_sum = np.bincount(indices, weights=directions, minlength=len(edges))
    graph = coo_matrix((np.ones(2 * len(edges), dtype=np.uint8),
                        (np.r_[edges[:, 0], edges[:, 1]], np.r_[edges[:, 1], edges[:, 0]])),
                       shape=(len(points), len(points))).tocsr()
    referenced = np.unique(tri)
    components = connected_components(graph[referenced][:, referenced], directed=False, return_labels=False)
    return {
        "input_vertices": len(vertices), "exact_unique_vertices": len(points), "triangles": len(faces),
        "bounds_m": [vertices.min(axis=0).tolist(), vertices.max(axis=0).tolist()],
        "area_m2_including_overlaps": float(twice_area.sum() / 2),
        "zero_area_triangles": int(np.count_nonzero(twice_area == 0.)),
        "duplicate_triangles": int(np.maximum(multiplicity - 1, 0).sum()),
        "boundary_edges": int(np.count_nonzero(counts == 1)),
        "nonmanifold_edges": int(np.count_nonzero(counts > 2)),
        "inconsistent_winding_edges": int(np.count_nonzero((counts == 2) & (orientation_sum != 0))),
        "connected_vertex_components": int(components),
        "scope": "Exact-coordinate topology only. Intersections, gaps at finite tolerance, shell overlaps and normal direction require independent checks.",
    }


def export_candidate(paths, output):
    """Write one immutable STL candidate and an audit into a new directory."""
    paths = sorted(Path(p).resolve() for p in paths)
    if not paths or len(set(paths)) != len(paths):
        raise ValueError("expected distinct source files")
    meshes = [trimesh.load_mesh(path, process=False) for path in paths]
    if any(not isinstance(mesh, trimesh.Trimesh) for mesh in meshes):
        raise ValueError("each source must contain exactly one triangle mesh")
    combined = trimesh.util.concatenate(meshes)
    # Match the coordinate centering used by foam_hull._mesh. The original
    # visual MJCF mounts these source assets 0.0725 m above the body origin.
    translation = -combined.bounds.mean(axis=0)
    combined.apply_translation(translation)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    surface = output / "candidate.stl"
    surface.write_bytes(trimesh.exchange.stl.export_stl(combined))
    # STL stores float32 coordinates. Inspect the actual exported surface.
    exported = trimesh.load_mesh(surface, process=False)
    source_rows = []
    for path, mesh in zip(paths, meshes, strict=True):
        source_rows.append({"path": str(path), "sha256": sha256(path),
                            "topology": audit(mesh.vertices, mesh.faces)})
    def git(*args):
        return subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()
    report = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "revision": git("rev-parse", "HEAD"), "working_tree_status": git("status", "--short"),
        "units": "m", "source_frame": "OBJ coordinates; visual MJCF uses a +0.0725 m z mount offset",
        "translation_m": translation.tolist(), "stl_sha256": sha256(surface),
        "source_files": source_rows, "exported_topology": audit(exported.vertices, exported.faces),
        "scope": ["Unrepaired visual wetted-surface candidate, excluding moving propellers.",
                  "No voxel filling, Boolean union, closure or displaced-water calculation was applied.",
                  "STL uses float32 coordinates. Reuse this exact file and SHA-256 for every mesh refinement.",
                  "Topology counts alone do not establish a valid CFD boundary or preserve every physical frame opening.",
                  "Inspect intersections, normals, open edges, gaps and overlaps with surfaceCheck and visual review before meshing.",
                  "The sealed displacement solids are a separate hydrostatics approximation, not this surface."],
    }
    (output / "audit.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New output directory")
    args = parser.parse_args()
    report = export_candidate(ASSETS.glob("body_material_*.obj"), args.output)
    print(f"Wrote {args.output / 'candidate.stl'} sha256={report['stl_sha256']}")
    print(json.dumps(report["exported_topology"], indent=2))


if __name__ == "__main__":
    main()
