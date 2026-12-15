"""Use synthetic root-body measurements to check CAD calibration plumbing."""
from copy import deepcopy
import json

import mujoco as mj
import numpy as np
import pytest

from tools.vehicle_trial import PLANT, load_plant, scene_digest


BODY = {"mass_kg": 10.4, "com_m": [.002, -.001, .012], "inertia_kg_m2": [.12, .20, .28]}
ADDED = [.3, .2, .4, .001, .002, .001]


def _load(tmp_path, added):
    standard = json.loads((PLANT / "config/sim_profiles_bluerov2.json").read_text())["bluerov2_standard"]
    standard.update(displacement_source="bluerov2_cad", cad_body=BODY,
                    added_mass_linear=added[:3], added_mass_angular=added[3:])
    path = tmp_path / "profile.json"
    path.write_text(json.dumps({"trial": standard}))
    return load_plant(["--headless", "--engine", "newton-mujoco", "--profile", "trial", "--profile-file", str(path)])


def test_calibration_changes_both_solvers_without_modifying_the_stock_scene(tmp_path):
    _, initial, _, setup, _, loaded = _load(tmp_path, ADDED)
    model = initial.model
    assert model.body_mass[1] == pytest.approx(BODY["mass_kg"])
    np.testing.assert_allclose(model.body_inertia[1], BODY["inertia_kg_m2"])
    np.testing.assert_allclose(model.body_ipos[1], BODY["com_m"])
    hyd = setup.physics.underwater_wrench_runtime.hydrodynamics
    np.testing.assert_array_equal(hyd.added_mass_diag, ADDED)
    stock = {"displacement_source": "bluerov2_cad"}
    assert scene_digest(loaded.sim_profile) != scene_digest(stock)
    from sim.physics.blue_collision import resolve_cad_scene, SCENES
    original = mj.MjModel.from_xml_path(resolve_cad_scene(SCENES / "bluerov2_research_pool_scene.xml"))
    assert original.body_mass[1] == pytest.approx(10.01194)


@pytest.mark.parametrize("key,value", [("mass_kg", 0.), ("mass_kg", True), ("com_m", [0., np.nan, 0.]),
                                        ("inertia_kg_m2", [.1, .2, .4]), ("inertia_kg_m2", [.1, .1])])
def test_invalid_mass_data_cannot_reach_a_solver(key, value):
    from sim.physics.blue_collision import resolve_cad_scene, SCENES
    body = deepcopy(BODY)
    body[key] = value
    with pytest.raises(ValueError, match="cad_body"):
        resolve_cad_scene(SCENES / "bluerov2_research_pool_scene.xml", cad_body=body)


def test_unsafe_added_mass_is_rejected_at_cpu_setup(tmp_path):
    with pytest.raises(ValueError, match="stability"):
        _load(tmp_path, [0., 0., 0., 0., 0., .13])


def test_fine_profile_uses_more_float_sections_without_changing_body_mass():
    _, initial, _, setup, _, _ = load_plant(["--headless", "--engine", "mujoco",
                                              "--profile", "bluerov2_cad_fine"])
    hyd = setup.physics.underwater_wrench_runtime.hydrodynamics
    assert len(hyd.displacement_hull.solids) == 206
    assert initial.model.body_mass[1] == pytest.approx(10.01194)
    np.testing.assert_array_equal(hyd.added_mass_diag, np.zeros(6))
