"""Exercise creation of inspectable vehicle inputs from local files."""
import json
from pathlib import Path

import pytest

from tools import vehicle_draft, vehicle_example, vehicle_inputs


def test_draft_without_physical_data_is_incomplete(tmp_path):
    source = tmp_path / "source"
    vehicle_example.create(source)
    output = tmp_path / "draft"
    report = vehicle_draft.create(source / "model/hull.stl", output, name="Draft", scale_m=.001,
                                  train={"pulse": source / "bags/pulse"},
                                  holdout={"turn": source / "bags/turn"})
    spec = json.loads((output / "import.json").read_text())
    assert "body" not in spec and "thrusters" not in spec and "water" not in spec
    assert report["provenance"]["body"] == "missing"
    assert report["provenance"]["model"] == "supplied"
    assert report["geometry"]["bounds_m"]
    assert set(spec["topics"]) == {"rc-out", "attitude", "pressure2", "battery", "velocity"}
    assert not report["ready"]
    assert vehicle_inputs.inspect_source(output, details=False)["errors"]


def test_template_draft_can_build_and_never_overwrites_inputs(tmp_path):
    source = tmp_path / "source"
    vehicle_example.create(source)
    output = tmp_path / "draft"
    before = (source / "import.json").read_bytes()
    report = vehicle_draft.create(source / "model/hull.stl", output, name="Draft", scale_m=.001,
                                  train={"pulse": source / "bags/pulse"},
                                  holdout={"turn": source / "bags/turn"}, template=source / "import.json")
    assert report["ready"] and report["provenance"]["body"] == "template"
    assert not vehicle_inputs.inspect_source(output)["errors"]
    assert (source / "import.json").read_bytes() == before
    with pytest.raises(FileExistsError):
        vehicle_draft.create(source / "model/hull.stl", output, name="Draft")
    with pytest.raises(ValueError, match="outside"):
        vehicle_draft.create(source / "model/hull.stl", source / "bags/pulse/new", name="Draft",
                             train={"pulse": source / "bags/pulse"})


def test_trial_names_and_model_scale_are_not_guessed(tmp_path):
    source = tmp_path / "source"
    vehicle_example.create(source)
    with pytest.raises(ValueError, match="trial"):
        vehicle_draft.create(source / "model/hull.stl", tmp_path / "out", name="Draft",
                             train={"same": source / "bags/pulse"},
                             holdout={"same": source / "bags/turn"})
    report = vehicle_draft.create(source / "model/hull.stl", tmp_path / "unscaled", name="Draft")
    assert report["provenance"]["scale_m"] == "missing"
    assert report["geometry"] is None


def test_module_entrypoint_works_in_a_fresh_process(tmp_path):
    import os
    import subprocess
    import sys

    source = tmp_path / "source"
    vehicle_example.create(source)
    output = tmp_path / "draft"
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    run = subprocess.run([sys.executable, "-m", "tools.vehicle_draft", str(source / "model/hull.stl"),
                          "--output", str(output), "--name", "Draft", "--scale-m", ".001"],
                         check=True, capture_output=True, text=True, env=env)
    assert not json.loads(run.stdout)["ready"]
    assert (output / "import.json").is_file()


def test_urdf_draft_copies_only_referenced_assets_and_refuses_symlinks(tmp_path):
    src = tmp_path / 'models'
    src.mkdir()
    (src / 'part.stl').write_text('solid a\nendsolid a\n')
    (src / 'private.txt').write_text('do not copy')
    model = src / 'robot.urdf'
    model.write_text('<robot name="a"><link name="b"><visual><geometry><mesh filename="part.stl"/></geometry></visual></link></robot>')
    out = tmp_path / 'out'
    vehicle_draft.create(model, out, name='Draft')
    assert (out / 'model/part.stl').is_file()
    assert not (out / 'model/private.txt').exists()
    (src / 'link.stl').symlink_to(src / 'part.stl')
    model.write_text(model.read_text().replace('part.stl', 'link.stl'))
    with pytest.raises(ValueError, match='symbolic'):
        vehicle_draft.create(model, tmp_path / 'bad', name='Draft')
    model.write_text(model.read_text().replace('link.stl', '../outside.stl'))
    with pytest.raises(ValueError, match='outside'):
        vehicle_draft.create(model, tmp_path / 'escape', name='Draft')


def test_mjcf_draft_copies_compiler_assets_and_includes_only(tmp_path):
    source = tmp_path / 'models'
    (source / 'mesh').mkdir(parents=True)
    (source / 'mesh/hull.stl').write_text('solid a\nendsolid a\n')
    (source / 'part.xml').write_text('<mujocoinclude><worldbody/></mujocoinclude>')
    (source / 'private.txt').write_text('do not copy')
    model = source / 'scene.xml'
    model.write_text('<mujoco><compiler meshdir="mesh"/><asset><mesh name="hull" file="hull.stl"/></asset><include file="part.xml"/></mujoco>')
    vehicle_draft.create(model, tmp_path / 'out', name='Draft')
    assert (tmp_path / 'out/model/mesh/hull.stl').is_file()
    assert (tmp_path / 'out/model/part.xml').is_file()
    assert not (tmp_path / 'out/model/private.txt').exists()


def test_draft_copies_only_recorded_bag_files(tmp_path):
    source = tmp_path / "example"
    vehicle_example.create(source)
    bag = source / "bags/pulse"
    (bag / "unrelated.txt").write_text("local")
    (bag / "other.db3").write_bytes(b"unrelated")
    args = dict(name="draft", train={"pulse": bag}, holdout={"turn": source / "bags/turn"},
                template=source / "import.json")
    output = tmp_path / "draft"
    model = source / "model/hull.stl"
    assert vehicle_draft.create(model, output, **args)["ready"]
    assert {f.name for f in (output / "bags/pulse").iterdir()} == {"metadata.yaml", "pulse.db3"}
    (bag / "pulse.db3").rename(tmp_path / "outside.db3")
    (bag / "pulse.db3").symlink_to(tmp_path / "outside.db3")
    with pytest.raises(ValueError, match="symbolic"):
        vehicle_draft.create(model, tmp_path / "second", **args)
