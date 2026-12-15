"""Validate geometry import against the actual MuJoCo and fitting contracts."""

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import pytest
import trimesh

from import_geometry import build_geometry, preview_geometry
from real2sim_fit import _geometry


def thrusters():
    return [
        {"name": "forward", "kind": "horizontal", "pos_m": [0., -.2, 0.], "direction": [1., 0., 0.],
         "pwm_sign": 1, "forward_sign": -1, "spin_sign": 1},
        {"name": "lift", "kind": "vertical", "pos_m": [.3, 0., 0.], "direction": [0., 0., 1.],
         "pwm_sign": -1, "forward_sign": 1, "spin_sign": -1},
    ]


def test_stl_preview_build_and_runtime_forces(tmp_path):
    root = tmp_path / "input"
    (root / "model").mkdir(parents=True)
    trimesh.creation.box(extents=[1000, 500, 250]).export(root / "model" / "hull.stl")
    spec = {"model": "model/hull.stl", "scale_m": .001, "thrusters": thrusters(),
            "body": {"mass_kg": 10, "com_m": [.1, 0, 0], "inertia_kg_m2": [1, 2, 2.5]},
            "water": {"density_kg_m3": 1025., "gravity_m_s2": 9.81}}
    preview = preview_geometry(root, {"model": "model/hull.stl", "scale_m": .001})
    np.testing.assert_allclose(preview["bounds_m"], [[-.5, -.25, -.125], [.5, .25, .125]])
    assert preview["volume_m3"] == pytest.approx(.125)
    assert {tuple(p) for p in preview["top_outline_m"]} == {(x, y) for x in (-.5, .5) for y in (-.25, .25)}
    result = build_geometry(root, spec, tmp_path / "output")
    assert result["scene"] == "model/scene.xml"
    assert result["physical"] == spec["body"]
    scene = tmp_path / "output" / result["scene"]
    model = mujoco.MjModel.from_xml_path(str(scene))
    assert model.body("base_link").mass[0] == pytest.approx(10)
    assert model.opt.density == 1025
    np.testing.assert_allclose(model.opt.gravity, [0, 0, -9.81])
    from sim.physics.fluid_contract import configure_fluid_model_contract
    configure_fluid_model_contract(model=model, scene_path=str(scene), scene_fluid_density=1025,
                                   scene_fluid_viscosity=.001, fluid_model="legacy")
    assert model.opt.density == 0 and model.opt.viscosity == 0
    geometry, _, inertia, com = _geometry(scene, spec["thrusters"])
    np.testing.assert_allclose(inertia, [1, 2, 2.5])
    np.testing.assert_allclose(com, [.1, 0, 0])
    np.testing.assert_allclose(geometry[0], [1, 0, 0, 0, 0, -.2])
    np.testing.assert_allclose(geometry[1], [0, 0, -1, 0, .2, 0])
    data = mujoco.MjData(model)
    data.ctrl[:] = [4, 0]
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.qfrc_actuator[:3], [4, 0, 0])
    assert json.dumps(result, allow_nan=False)
    assert (root / "model" / "hull.stl").is_file()
    with pytest.raises(FileExistsError):
        build_geometry(root, spec, tmp_path / "output")


def test_obj_and_urdf_fixed_geometry(tmp_path):
    root = tmp_path / "input"
    (root / "model").mkdir(parents=True)
    trimesh.creation.box(extents=[1, 2, 3]).export(root / "model" / "hull.obj")
    preview = preview_geometry(root, {"model": "model/hull.obj", "scale_m": .5})
    np.testing.assert_allclose(np.array(preview["bounds_m"])[1], [.25, .5, .75])
    (root / "model" / "rigid.urdf").write_text('''<robot name="uuv">
      <link name="body"><visual><geometry><box size="2 1 1"/></geometry></visual></link>
      <link name="part"><visual><origin xyz="0.5 0 0"/><geometry><sphere radius="0.25"/></geometry></visual></link>
      <joint name="fixed" type="fixed"><parent link="body"/><child link="part"/><origin xyz="1 0 0"/></joint>
    </robot>''')
    spec = {"model": "model/rigid.urdf", "thrusters": thrusters(),
            "body": {"mass_kg": 10, "com_m": [0, 0, 0], "inertia_kg_m2": [1, 2, 2.5]}}
    result = build_geometry(root, spec, tmp_path / "out")
    assert result["bounds_m"][1][0] == pytest.approx(1.75)
    assert result["volume_m3"] is None  # Overlapping visual parts are not a union volume.
    assert mujoco.MjModel.from_xml_path(str(tmp_path / "out" / result["scene"])).nu == 2


def test_single_link_urdf_uses_explicit_inertia(tmp_path):
    root = tmp_path / "input"
    (root / "model").mkdir(parents=True)
    urdf = root / "model" / "body.urdf"
    urdf.write_text('''<robot name="uuv"><link name="body">
        <inertial><origin xyz="0.1 0 0"/><mass value="10"/>
        <inertia ixx="1" iyy="2" izz="2.5" ixy="0" ixz="0" iyz="0"/></inertial>
        <visual><geometry><cylinder length="2" radius="0.3"/></geometry></visual>
        </link></robot>''')
    spec = {"model": "model/body.urdf", "thrusters": thrusters()}
    assert preview_geometry(root, spec)["physical"]["mass_kg"] == 10
    result = build_geometry(root, spec, tmp_path / "out")
    assert result["physical"]["com_m"] == [.1, 0, 0]
    urdf.write_text(urdf.read_text().replace('ixy="0"', 'ixy=".1"'))
    with pytest.raises(ValueError, match="off-diagonal"):
        preview_geometry(root, spec)
    urdf.write_text(urdf.read_text().replace('ixy=".1"', 'ixy="0"').replace(
        '<origin xyz="0.1 0 0"/>', '<origin xyz="0.1 0 0" rpy="0 .1 0"/>'))
    with pytest.raises(ValueError, match="inertial rotation"):
        preview_geometry(root, spec)


def test_reject_missing_unphysical_and_unsafe_inputs(tmp_path):
    root = tmp_path / "input"
    (root / "model").mkdir(parents=True)
    trimesh.creation.box().export(root / "model" / "hull.stl")
    spec = {"model": "model/hull.stl", "scale_m": 1.0, "thrusters": thrusters()}
    with pytest.raises(ValueError, match="body mass"):
        build_geometry(root, spec, tmp_path / "a")
    spec["body"] = {"mass_kg": 1, "com_m": [0, 0, 0], "inertia_kg_m2": [1, 1, 5]}
    with pytest.raises(ValueError, match="triangle"):
        build_geometry(root, spec, tmp_path / "b")
    with pytest.raises(ValueError, match="under model"):
        preview_geometry(root, {"model": "../outside.stl"})
    spec["body"]["inertia_kg_m2"] = [1, 1, 1]
    spec["thrusters"][0]["direction"] = [2, 0, 0]
    with pytest.raises(ValueError, match="unit vector"):
        build_geometry(root, spec, tmp_path / "c")


def test_mjcf_copy_validates_includes_and_preserves_sensors(tmp_path):
    root = tmp_path / "input"
    (root / "model").mkdir(parents=True)
    scene = root / "model" / "scene.xml"
    scene.write_text('''<mujoco><worldbody><body name="base_link"><freejoint name="world_joint"/>
      <inertial pos="0 0 0" mass="10" diaginertia="1 2 2.5"/>
      <site name="thr_forward"/><site name="imu_site"/></body></worldbody>
      <actuator><motor name="forward" site="thr_forward" gear="1 0 0 0 0 0"/></actuator>
      <sensor><gyro name="imu_gyro" site="imu_site"/></sensor></mujoco>''')
    spec = {"model": "model/scene.xml", "thrusters": [thrusters()[0]]}
    result = build_geometry(root, spec, tmp_path / "out")
    assert result["physical"]["mass_kg"] == 10
    with pytest.raises(ValueError, match="body override"):
        build_geometry(root, {**spec, "body": result["physical"]}, tmp_path / "bad-body")
    with pytest.raises(ValueError, match="density and gravity"):
        build_geometry(root, {**spec, "water": {"density_kg_m3": 1025, "gravity_m_s2": 9.8}}, tmp_path / "water")
    assert ET.parse(tmp_path / "out" / result["scene"]).find(".//gyro") is not None
    (root / "model" / "bad.xml").write_text('<mujoco><include file="../outside.xml"/></mujoco>')
    with pytest.raises(ValueError, match="External MJCF path"):
        build_geometry(root, spec, tmp_path / "out2")


def test_mjcf_extension_and_internal_relative_asset(tmp_path):
    root = tmp_path / "input"
    (root / "model" / "scenes").mkdir(parents=True)
    (root / "model" / "assets").mkdir()
    trimesh.creation.box().export(root / "model" / "assets" / "hull.stl")
    scene = root / "model" / "scenes" / "main.mjcf"
    scene.write_text('''<mujoco><asset><mesh name="hull" file="../assets/hull.stl"/></asset>
       <worldbody><body name="base_link"><freejoint name="world_joint"/>
       <inertial pos="0 0 0" mass="10" diaginertia="1 2 2.5"/>
       <geom type="mesh" mesh="hull"/><site name="thr_forward"/>
       </body></worldbody><actuator><motor name="forward" site="thr_forward"
       gear="1 0 0 0 0 0"/></actuator></mujoco>''')
    result = build_geometry(root, {"model": "model/scenes/main.mjcf", "thrusters": [thrusters()[0]]}, tmp_path / "out")
    assert result["scene"] == "model/scenes/main.mjcf"
    assert (tmp_path / "out/model/assets/hull.stl").is_file()


@pytest.mark.parametrize("link_first", [True, False])
def test_reject_unsafe_urdf_and_symlink_assets(tmp_path, monkeypatch, link_first):
    root = tmp_path / "input"
    (root / "model").mkdir(parents=True)
    urdf = root / "model" / "bad.urdf"
    urdf.write_text('''<robot name="bad"><link name="body"><visual><geometry>
        <mesh filename="../../outside.stl"/></geometry></visual></link></robot>''')
    with pytest.raises(ValueError, match="inside model"):
        preview_geometry(root, {"model": "model/bad.urdf"})
    urdf.write_text('''<robot name="bad"><link name="body"/><link name="moving"/>
        <joint name="hinge" type="revolute"><parent link="body"/><child link="moving"/></joint></robot>''')
    with pytest.raises(ValueError, match="fixed joints"):
        preview_geometry(root, {"model": "model/bad.urdf"})
    outside = tmp_path / "outside.xml"
    outside.write_text("<mujoco/>")
    (root / "model" / "linked.xml").symlink_to(outside)
    scene = root / "model" / "scene.xml"
    scene.write_text('<mujoco><include file="linked.xml"/></mujoco>')
    # Filesystem iteration order varies across runners. Both orders must
    # reject the symlink before parsing a scene that references its target.
    entries = [root / "model" / "linked.xml", scene, urdf]
    if not link_first:
        entries.reverse()
    monkeypatch.setattr(Path, "rglob", lambda self, pattern: iter(entries))
    with pytest.raises(ValueError, match="symbolic links"):
        build_geometry(root, {"model": "model/scene.xml", "thrusters": [thrusters()[0]]}, tmp_path / "out")
