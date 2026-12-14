"""The number of boundary patches does not determine component count."""
import pytest

from tools.foam_patch_components import hull_components


def test_components_use_shared_edges_and_respect_patch_offset(tmp_path):
    mesh = tmp_path / "constant/polyMesh"
    mesh.mkdir(parents=True)
    (mesh / "boundary").write_text("hull { nFaces 3; startFace 1; }")
    (mesh / "faces").write_text("3(1 2 5)\n3(1 2 3)\n3(3 2 4)\n3(1 5 6)\n")
    assert hull_components(tmp_path) == ([1, 2], {1: 7, 2: 1})
    (mesh / "faces").write_text("3(1 2 5)\n")
    with pytest.raises(ValueError, match="ASCII"):
        hull_components(tmp_path)
