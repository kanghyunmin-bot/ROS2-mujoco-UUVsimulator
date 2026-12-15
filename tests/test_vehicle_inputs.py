"""Require a complete physical description before fitting a mesh."""
import json

import pytest

from tools.vehicle_inputs import inspect_source


def make_spec(root):
    for name in ("model/test.obj", "config/profile.json", "config/curve.json"):
        path = root / name
        path.parent.mkdir(exist_ok=True)
        path.touch()
    for name in ("turn", "dive"):
        (root / "bags" / name).mkdir(parents=True)
    spec = dict(version=1, name="tank", model="model/test.obj", scale_m=.001,
                frame="FLU", profile_file="config/profile.json", base_profile="base",
                thruster_perf_file="config/curve.json",
                body=dict(mass_kg=8, com_m=[0, 0, 0], inertia_kg_m2=[.1, .2, .2]),
                thrusters=[dict(name="lift", kind="vertical", pos_m=[0, 0, 0],
                                direction=[0, 0, 1], pwm_sign=1, forward_sign=1, spin_sign=-1)],
                sensors=dict(pressure=dict(pos_m=[0, 0, 0], quat_wxyz=[1, 0, 0, 0])),
                train=["turn"], holdout=["dive"], velocity_frame="body_flu",
                water=dict(surface_pressure_pa=101325, density_kg_m3=1000, gravity_m_s2=9.80665))
    (root / "import.json").write_text(json.dumps(spec))
    return spec


def test_input_contract_and_override_isolation(tmp_path):
    spec = make_spec(tmp_path)
    report = inspect_source(tmp_path, overrides={"scale_m": .01}, details=False)
    assert not report["errors"]
    assert report["settings"]["scale_m"] == .01
    assert report["provenance"]["scale_m"] == "override"
    assert json.loads((tmp_path / "import.json").read_text()) == spec


@pytest.mark.parametrize(("key", "value"), [
    ("model", "../outside.obj"), ("frame", "FRD"), ("scale_m", 0),
    ("body", {"mass_kg": 1, "com_m": [0, 0, 0], "inertia_kg_m2": [1, 1, 3]}),
    ("train", ["dive"]), ("water", {}), ("holdout", []), ("thrusters", []),
])
def test_reject_invalid_import(tmp_path, key, value):
    spec = make_spec(tmp_path)
    (tmp_path / "import.json").write_text(json.dumps({**spec, key: value}))
    assert inspect_source(tmp_path, details=False)["errors"]


def test_preview_never_guesses_mass_or_mounts(tmp_path):
    spec = make_spec(tmp_path)
    del spec["body"]
    del spec["thrusters"][0]["direction"]
    (tmp_path / "import.json").write_text(json.dumps(spec))
    result = inspect_source(tmp_path, details=False)
    assert result["provenance"]["body"] == "missing"
    assert "direction" in str(result["errors"])
    assert "mass_kg" in str(result["errors"])
