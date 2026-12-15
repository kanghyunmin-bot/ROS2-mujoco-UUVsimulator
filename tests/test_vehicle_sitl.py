"""Check physical mixer validation for generated SITL vehicles."""
from copy import deepcopy
import json
from types import SimpleNamespace

import pytest
import trimesh

from tools.vehicle_sitl import CustomConsole, configuration
from import_geometry import build_geometry
from real2sim_scene import prepare_scene
from sim.runtime.vehicle_manifest import runtime_thruster_mapping, validate_vectored


def vehicle(tmp_path):
    source = tmp_path / "source"
    (source / "model").mkdir(parents=True)
    trimesh.creation.box(extents=[.5, .3, .2]).export(source / "model" / "hull.stl")
    directions = [(-1, -1, 0), (-1, 1, 0), (1, -1, 0), (1, 1, 0), (0, 0, -1), (0, 0, -1)]
    positions = [(.2, -.12, 0), (.2, .12, 0), (-.2, -.12, 0), (-.2, .12, 0), (0, -.1, 0), (0, .1, 0)]
    spec = {"model": "model/hull.stl", "scale_m": 1., "body": {"mass_kg": 15., "com_m": [0, 0, 0],
            "inertia_kg_m2": [.1, .2, .25]}, "thrusters": []}
    for i, (pos, direction) in enumerate(zip(positions, directions)):
        scale = 2**-.5 if i < 4 else 1.
        spec["thrusters"].append(dict(name=f"t{i+1}", kind="horizontal" if i < 4 else "vertical",
            pos_m=pos, direction=[scale*x for x in direction], pwm_sign=1, forward_sign=1, spin_sign=1))
    package = tmp_path / "package"
    package.mkdir()
    build_geometry(source, spec, package)
    final = tmp_path / "final"
    sensors = {k: {"pos_m": [0, 0, 0], "quat_wxyz": [1, 0, 0, 0]} for k in ("imu", "pressure", "dvl")}
    sensors["dvl"]["quat_wxyz"] = [0, 1, 0, 0]
    prepare_scene(package / "model/scene.xml", package / "model", sensors, final / "model")
    return final / "model/scene.xml", spec


def test_vectored_accepts_generated_rigid_vehicle_and_rejects_wrong_mixer(tmp_path):
    scene, spec = vehicle(tmp_path)
    data = validate_vectored(scene, spec)
    assert data["channels"] == [f"t{i}" for i in range(1, 7)]
    path = tmp_path / "vehicle.json"
    path.write_text(json.dumps(spec))
    args = SimpleNamespace(vehicle="custom", vehicle_manifest=str(path), scene=str(scene), sitl=True,
                           sitl_mixer="vectored", pwm_layout="standard")
    assert runtime_thruster_mapping(args)[2] == tuple(data["channels"])
    args.sitl_mixer = None
    with pytest.raises(ValueError, match="explicitly validated"):
        runtime_thruster_mapping(args)
    for change in ("order", "sign", "count"):
        changed = deepcopy(spec)
        if change == "order":
            changed["thrusters"][0], changed["thrusters"][1] = changed["thrusters"][1], changed["thrusters"][0]
        elif change == "sign":
            changed["thrusters"][0]["pwm_sign"] = -1
        else:
            changed["thrusters"].pop()
        with pytest.raises(ValueError, match="VECTORED"):
            validate_vectored(scene, changed)


def test_unfinished_vehicle_cannot_be_launched(tmp_path):
    with pytest.raises(FileNotFoundError):
        configuration(tmp_path)


def test_vectored_rejects_upward_dvl(tmp_path):
    scene, spec = vehicle(tmp_path)
    content = scene.read_text()
    # The generated scene uses an inverted DVL so its +Z sensing axis faces down.
    assert 'name="dvl_site"' in content
    from xml.etree import ElementTree
    tree = ElementTree.parse(scene)
    tree.find(".//site[@name='dvl_site']").set("quat", "1 0 0 0")
    tree.write(scene)
    with pytest.raises(ValueError, match="DVL site axis to face down"):
        validate_vectored(scene, spec)


def test_custom_station_exposes_instruments_and_blocks_stock_scene():
    console = CustomConsole(None, 8779, "<test-vehicle>", [f"motor_{i}" for i in range(6)])
    ws = SimpleNamespace(respond=lambda code, body: SimpleNamespace(status_code=code, body=body))
    def request(path, headers=None):
        return SimpleNamespace(path=path, headers=headers or {"Host": "127.0.0.1:8779"})

    page = console._request(ws, request("/"))
    assert b"&lt;test-vehicle&gt;" in page.body and b"motor_0" in page.body
    assert b"data-vehicle=" in page.body and int(page.headers["Content-Length"]) == len(page.body)
    assert console._request(ws, request("/calibrate")).status_code == 404
    assert console._request(ws, request("/scene")).status_code == 404
    assert console._request(ws, request("/", {"Host": "example.org"})).status_code == 403


def test_vectored_example_builds_six_validated_channels(tmp_path):
    from tools.vehicle_example import create
    from tools.vehicle_lab import build, replay

    source, output = tmp_path / "input", tmp_path / "result"
    create(source, vectored=True)
    build(source, output, evaluations=1)
    assert configuration(output)["mixer"]["channels"] == ["FR", "FL", "RR", "RL", "VR", "VL"]
    assert replay(output)["max_absolute_difference"] == 0
    (output / "vehicle/profiles.json").write_text("{}")
    with pytest.raises(ValueError, match="changed"):
        configuration(output)


def test_custom_renderer_uses_the_generated_scene_when_supported(tmp_path):
    import numpy as np
    import mujoco
    from unittest.mock import MagicMock
    from uuv_mujoco.viser_scene import PoolScene

    scene, spec = vehicle(tmp_path)
    assert validate_vectored(scene, spec)["pool_view"]
    names = [item["name"] for item in spec["thrusters"]]
    console = CustomConsole(None, 8779, "Generated", names, scene=scene)
    assert console.scene_path == scene
    server = MagicMock()
    view = PoolScene(server, console.scene_path)
    model = mujoco.MjModel.from_xml_path(str(scene))
    frame = np.r_[.1, 0., model.qpos0, np.zeros(6)]
    frame[2] = .32
    view.draw(frame)
    assert view.center[0] == pytest.approx(.32)
    assert view.model.nmesh == 1 and view.model.nu == 6
    assert view.pool_center[2] == pytest.approx(-4.)
    scene.write_text(scene.read_text().replace("pool_floor", "other_floor"))
    assert not validate_vectored(scene, spec)["pool_view"]
