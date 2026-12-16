"""A display simplification must leave source geometry and small parts intact."""
import numpy as np

from uuv_mujoco.viser_scene import compact_mesh


def test_visual_cluster_preserves_inputs_winding_and_indices():
    points = np.array([[0., 0, 0], [.0001, 0, 0], [0, .05, 0], [0, 0, .1]], dtype=np.float32)
    tris = np.array([[0, 2, 3], [1, 2, 3], [0, 1, 2]], dtype=np.int32)
    old_points, old_tris = points.copy(), tris.copy()
    v, f = compact_mesh(points, tris)
    np.testing.assert_array_equal(points, old_points)
    np.testing.assert_array_equal(tris, old_tris)
    assert v.dtype == points.dtype and f.dtype == tris.dtype
    assert f.shape == (1, 3) and len(v) == 3
    assert np.cross(v[f[0, 1]]-v[f[0, 0]], v[f[0, 2]]-v[f[0, 0]])[0] > 0


def test_tiny_part_has_original_geometry_if_all_faces_collapse():
    points = np.eye(3, dtype=np.float32)*.0001
    tris = np.array([[0, 1, 2]], dtype=np.int32)
    v, f = compact_mesh(points, tris)
    np.testing.assert_array_equal(points, v)
    np.testing.assert_array_equal(tris, f)
