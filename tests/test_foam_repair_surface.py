"""Preserve distinct open-frame proxy pieces and validate tube assembly."""
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from tools.foam_repair_surface import BOXES, SCENE, candidate, components, merged_cylinder, TUBES


def model():
    return mj.MjModel.from_xml_path(str(SCENE))


def test_components_are_closed_and_rails_leave_gap():
    parts = components(model(), 32)
    assert set(parts) == {*BOXES, *TUBES}
    assert all(mesh.is_watertight and mesh.is_winding_consistent for mesh in parts.values())
    # This explicit geometric opening survives. It does not validate the CAD.
    assert parts['frame_port'].bounds[0,1] > parts['frame_starboard'].bounds[1,1]
    assert parts['electronics'].extents[0] == pytest.approx(.348, abs=1e-7)
    assert parts['battery'].extents[0] == pytest.approx(.268, abs=1e-7)


def test_tube_piece_misalignment_or_gap_is_rejected():
    m = model()
    index = m.geom('battery_enclosure_cap_front').id
    m.geom_pos[index,0] += .001
    with pytest.raises(ValueError, match='gaps or overlaps'):
        merged_cylinder(m, TUBES['battery'], 32)
    m.geom_pos[index,0] -= .001
    m.geom_pos[index,1] += .001
    with pytest.raises(ValueError, match='radius and axis'):
        merged_cylinder(m, TUBES['battery'], 32)


def test_output_reports_each_part_and_cannot_overwrite(tmp_path):
    out = tmp_path/'new'
    result = candidate(out, sections=12)
    assert result == json.loads((out/'report.json').read_text())
    assert len(result['components']) == 6
    assert all(row['topology']['boundary_edges'] == 0 for row in result['components'])
    assert all(row['topology']['nonmanifold_edges'] == 0 for row in result['components'])
    assert (out/'candidate.stl').is_file()
    with pytest.raises(FileExistsError):
        candidate(out, sections=12)
    assert json.loads((out/'report.json').read_text()) == result


def test_exact_box_union_preserves_volume_and_open_channel():
    m = model()
    separate = components(m, 32)
    fused = components(m, 32, union_rails=True)
    assert len(fused) == 4
    for side in ('port','starboard'):
        rail, foam = separate['frame_'+side], separate['foam_'+side]
        overlap = np.maximum(0., np.minimum(rail.bounds[1],foam.bounds[1])-np.maximum(rail.bounds[0],foam.bounds[0]))
        expected = rail.volume + foam.volume - np.prod(overlap)
        union = fused['frame_foam_'+side]
        assert union.is_watertight and union.is_winding_consistent
        assert union.volume == pytest.approx(expected,rel=1e-12)
    assert fused['frame_foam_port'].bounds[0,1] > fused['frame_foam_starboard'].bounds[1,1]
