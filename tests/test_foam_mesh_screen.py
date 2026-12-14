"""Input and provenance checks for an unexecuted mesh-only screen."""
import hashlib
import json

import pytest

from tools import foam_mesh_screen as screen


def test_levels_keep_identical_domain_and_fixed_surface():
    for level in (1,2,3):
        files = screen.case_text(level)
        block = files['system/blockMeshDict']
        snappy = files['system/snappyHexMeshDict']
        assert '(24 18 14)' in block
        assert '(-1 -0.75 -0.6)' in block
        assert f'level ({level} {level})' in snappy
        assert 'addLayers false;' in snappy
        assert 'maxGlobalCells 600000;' in snappy
        assert '(0.83 0.62 0.42)' in snappy
        assert 'caseDicts/mesh/generation/meshQualityDict.cfg' in snappy
    with pytest.raises(ValueError):
        screen.case_text(4)


def test_refuses_changed_surface_and_existing_output(tmp_path,monkeypatch):
    source=tmp_path/'source.stl'
    source.write_bytes(b'test surface')
    monkeypatch.setattr(screen,'EXPECTED',hashlib.sha256(source.read_bytes()).hexdigest())
    out=tmp_path/'cases'
    report=screen.prepare(out,source)
    assert json.loads((out/'manifest.json').read_text()) == report
    for row in report['cases']:
        path=out/f"level-{row['level']}"/'constant/triSurface/candidate.stl'
        assert hashlib.sha256(path.read_bytes()).hexdigest() == row['surface_sha256']
        assert not (path.parent.parent/'polyMesh').exists()
    with pytest.raises(FileExistsError):
        screen.prepare(out,source)
    source.write_bytes(b'changed')
    with pytest.raises(ValueError,match='surface hash'):
        screen.prepare(tmp_path/'other',source)
    assert not (tmp_path/'other').exists()
