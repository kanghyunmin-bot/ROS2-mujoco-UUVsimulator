"""Check surface defect counts and preservation of a fixed exported boundary."""

import hashlib
import json

import numpy as np
import pytest
import trimesh

from tools.audit_foam_surface import audit, export_candidate


def test_closed_and_open_box_have_expected_edge_topology():
    mesh = trimesh.creation.box(extents=[1., 2., 3.])
    closed = audit(mesh.vertices, mesh.faces)
    assert closed["boundary_edges"] == closed["nonmanifold_edges"] == 0
    assert closed["inconsistent_winding_edges"] == 0
    assert closed["area_m2_including_overlaps"] == pytest.approx(22.)
    opened = audit(mesh.vertices, mesh.faces[1:])
    assert opened["boundary_edges"] == 3
    assert opened["nonmanifold_edges"] == 0


def test_duplicate_nonmanifold_and_reversed_face_are_visible():
    mesh = trimesh.creation.box()
    duplicate = audit(mesh.vertices, np.vstack((mesh.faces, mesh.faces[0])))
    assert duplicate["duplicate_triangles"] == 1
    assert duplicate["nonmanifold_edges"] == 3
    reversed_faces = mesh.faces.copy()
    reversed_faces[0] = reversed_faces[0, ::-1]
    reversed_report = audit(mesh.vertices, reversed_faces)
    assert reversed_report["inconsistent_winding_edges"] == 3
    assert reversed_report["boundary_edges"] == 0


def test_disconnected_parts_and_exact_coordinate_weld():
    first = trimesh.creation.box()
    second = first.copy()
    second.apply_translation([3., 0., 0.])
    joined = trimesh.util.concatenate((first, second))
    # Duplicate all vertices as an STL reader does, preserving each triangle.
    soup = joined.triangles.reshape(-1, 3)
    faces = np.arange(len(soup)).reshape(-1, 3)
    report = audit(soup, faces)
    assert report["exact_unique_vertices"] == 16
    assert report["connected_vertex_components"] == 2
    assert report["boundary_edges"] == 0


def test_export_is_immutable_and_records_the_actual_stl(tmp_path):
    first = trimesh.creation.box()
    second = trimesh.creation.box()
    second.apply_translation([3., 0., 0.])
    sources = [tmp_path / "part-b.obj", tmp_path / "part-a.obj"]
    for mesh, path in zip((first, second), sources, strict=True):
        path.write_text(mesh.export(file_type="obj"))
    original = {p: p.read_bytes() for p in sources}
    out = tmp_path / "candidate"
    report = export_candidate(sources, out)
    surface = out / "candidate.stl"
    saved = json.loads((out / "audit.json").read_text())
    assert saved == report
    assert saved["stl_sha256"] == hashlib.sha256(surface.read_bytes()).hexdigest()
    assert saved["exported_topology"]["triangles"] == 24
    assert saved["exported_topology"]["connected_vertex_components"] == 2
    assert all(p.read_bytes() == contents for p, contents in original.items())
    with pytest.raises(FileExistsError):
        export_candidate(sources, out)
    assert json.loads((out / "audit.json").read_text()) == report


def test_reject_invalid_input():
    with pytest.raises(ValueError, match="finite vertices"):
        audit(np.array([[np.nan, 0., 0.]]), np.array([[0, 0, 0]]))
    with pytest.raises(ValueError, match="distinct source"):
        export_candidate([], "unused")
