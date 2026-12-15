"""Test the opt-in CAD-derived BlueROV2 side collision geometry."""
import json
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import pytest

import trimesh
from uuv_mujoco.sim.physics import blue_collision


@pytest.fixture(scope='module')
def scenes(tmp_path_factory):
    root = tmp_path_factory.mktemp('blue-collision')
    candidate = blue_collision.generate(root / 'candidate')
    scenes = candidate.parent
    body = blue_collision.SCENES / 'bluerov2/vehicle_body.xml'
    shutil.copyfile(body, scenes / 'bluerov2/original_body.xml')
    original = ET.parse(blue_collision.SCENES / 'bluerov2_research_pool_scene.xml')
    for node in original.iter('include'):
        if node.get('file') == 'bluerov2/vehicle_body.xml':
            node.set('file', 'bluerov2/original_body.xml')
    original.write(scenes / 'original.xml', encoding='unicode')
    return scenes / 'original.xml', candidate, root / 'candidate'


def probe(scene, point):
    """Return contacts with a two-millimetre static test sphere."""
    tree = ET.parse(scene)
    ET.SubElement(tree.find('worldbody'), 'geom', name='test_probe', type='sphere', size='.002',
                  pos=' '.join(str(v) for v in (-3.25 + point[0], point[1], -2 + point[2])))
    probe_path = scene.parent / 'test-probe.xml'
    tree.write(probe_path, encoding='unicode')
    model = mujoco.MjModel.from_xml_path(str(probe_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    target = model.geom('test_probe').id
    return {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1 if c.geom2 == target else c.geom2)
            for c in data.contact if target in (c.geom1, c.geom2)}


def test_open_sides_and_outer_frame_contact(scenes):
    prior, candidate, _ = scenes
    for side in (-1, 1):
        opening = (-.04, side * .155, -.03)
        assert f"frame_{'port' if side == 1 else 'starboard'}" in probe(prior, opening)
        assert not probe(candidate, opening)
        edge = (-.235, side * .165, -.03)
        assert not probe(prior, edge)
        assert any(n.startswith('cad_frame_') for n in probe(candidate, edge))


def test_dynamics_and_channels_are_unchanged_away_from_contacts(scenes):
    prior, candidate, _ = scenes
    models = [mujoco.MjModel.from_xml_path(str(path)) for path in (prior, candidate)]
    before, after = models
    assert (before.nq, before.nv, before.nu, before.nsensor) == (after.nq, after.nv, after.nu, after.nsensor)
    np.testing.assert_array_equal(before.body_mass, after.body_mass)
    np.testing.assert_array_equal(before.body_inertia, after.body_inertia)
    np.testing.assert_array_equal(before.qpos0, after.qpos0)
    np.testing.assert_array_equal(before.actuator_gear, after.actuator_gear)
    data = [mujoco.MjData(m) for m in models]
    for m, d in zip(models, data):
        for _ in range(100):
            mujoco.mj_step(m, d)
        assert d.ncon == 0
    np.testing.assert_allclose(data[0].qpos, data[1].qpos, atol=1e-13, rtol=0)
    np.testing.assert_allclose(data[0].qvel, data[1].qvel, atol=1e-13, rtol=0)


def test_geometry_report_and_fresh_destination(scenes):
    _, _, root = scenes
    report = json.loads((root / 'collision-report.json').read_text())
    assert report['frame_geoms'] == 12 and report['sample_pitch_m'] == .01
    for metrics in report['geometry'].values():
        assert metrics['candidate_covered'] > metrics['prior_covered']
        assert metrics['candidate_extra'] < metrics['prior_extra']
        assert len(metrics['rectangles']) == 6
    with pytest.raises(FileExistsError):
        blue_collision.generate(root)


def test_optional_shrouds_follow_all_six_motors_and_clear_rotors(tmp_path, scenes):
    prior, _, _ = scenes
    candidate = blue_collision.generate(tmp_path / 'shrouds', shrouds=True)
    report = json.loads((candidate.parents[1] / 'collision-report.json').read_text())
    assert report['frame_geoms'] == 12 and report['shroud_geoms'] == 24
    assert report['shroud_clearance_radius_m'] == .039
    for name in ('cw', 'ccw'):
        mesh = trimesh.load_mesh(blue_collision.ASSETS / f'prop_{name}.obj', process=False)
        assert np.max(np.linalg.norm(mesh.vertices[:, 1:3], axis=1)) < report['shroud_clearance_radius_m']
    source = mujoco.MjModel.from_xml_path(str(prior))
    extended = mujoco.MjModel.from_xml_path(str(candidate))
    np.testing.assert_array_equal(source.body_mass, extended.body_mass)
    np.testing.assert_array_equal(source.body_inertia, extended.body_inertia)
    data = [mujoco.MjData(model) for model in (source, extended)]
    for model, state in zip((source, extended), data):
        for _ in range(100):
            mujoco.mj_step(model, state)
        assert state.ncon == 0
    np.testing.assert_allclose(data[0].qpos, data[1].qpos, atol=1e-13, rtol=0)
    np.testing.assert_allclose(data[0].qvel, data[1].qvel, atol=1e-13, rtol=0)
    material = trimesh.load_mesh(blue_collision.ASSETS / 'body_material_10.obj', process=False)
    from scipy.spatial import cKDTree
    cad = cKDTree(material.vertices + [0, 0, .0725])
    for name in ('yaw_rf', 'yaw_lf', 'yaw_rr', 'yaw_lr', 'ver_rf', 'ver_lf'):
        site, actuator = source.site('thr_' + name), source.actuator(name)
        axis = np.asarray(actuator.gear[:3])
        axis /= np.linalg.norm(axis)
        radial = np.array([0., 0., 1.]) if abs(axis[2]) < .5 else np.array([1., 0., 0.])
        for direction in (radial, np.cross(axis, radial), -radial, -np.cross(axis, radial)):
            point = np.asarray(site.pos) - .008 * axis + .045 * direction
            assert cad.query(point)[0] < .01
            assert any(n.startswith('cad_shroud_' + name + '_') for n in probe(candidate, point))
        assert not any(n.startswith('cad_shroud_' + name + '_') for n in probe(candidate, site.pos))

        if name.startswith('ver_'):
            opening = site.pos + [0., 0., .035]
            assert any(n.startswith('foam_') for n in probe(prior, opening))
            assert not probe(candidate, opening)
            for x in (-.1, .1):
                assert any(n.startswith('cad_float_') for n in probe(candidate, opening + [x, 0., 0.]))


def test_dfki_replay_preserves_pool_and_uses_same_cad_body(tmp_path):
    path = blue_collision.SCENES / 'bluerov2_dfki_scene.xml'
    scene = Path(blue_collision.resolve_cad_scene(path))
    assert scene != path and scene.name == path.name
    model = mujoco.MjModel.from_xml_path(str(scene))
    assert model.geom('pool_floor').pos[2] == -8.
    assert model.geom('cad_float_port_fore').bodyid[0] == model.body('base_link').id
    custom = tmp_path / path.name
    assert blue_collision.resolve_cad_scene(custom) == custom
