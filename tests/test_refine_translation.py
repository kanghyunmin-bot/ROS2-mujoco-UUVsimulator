"""Interpolation must change only the registered translational drag keys."""
import copy
import json
import numpy as np
import pytest

from tools.refine_translation import blend, cal


def test_signed_interpolation_preserves_fitted_rotor_trim_and_angular_terms():
    fitted = cal.candidates()["previous_dfki_fit"]
    before = copy.deepcopy(fitted)
    signed = {
        "linear_damping_linear": [1., 2., 3.], "negative_velocity_linear_damping": [4., 5., 6.],
        "quadratic_damping_linear": [10., 11., 12.], "negative_velocity_quadratic_damping": [8., 9., 10.],
    }
    halfway = blend(fitted, signed, .5, 1.)
    for degree in ("linear", "quadratic"):
        key = degree + "_damping_linear"
        for k in (key, "negative_velocity_" + degree + "_damping"):
            np.testing.assert_allclose(halfway[k][:2], .5*(np.array(fitted[key][:2])+signed[k][:2]))
            assert halfway[k][2] == signed[k][2]
            assert blend(fitted, signed, 0., 0.)[k] == fitted[key]
    assert fitted == before
    for key in ("thruster_direct_gain_scales", "linear_damping_angular", "cob_z_offset", "added_mass_linear"):
        assert halfway[key] == before[key]
    for invalid in (-.1, 1.1, float("nan")):
        with pytest.raises(ValueError):
            blend(fitted, signed, invalid, .5)


@pytest.mark.parametrize("engine", ["mujoco", "newton-mujoco"])
def test_directional_drag_reaches_solver_only_once(tmp_path, simulator, engine):
    import mujoco
    baseline = cal.candidates()["standard"]
    values = {**baseline, "linear_damping_linear": [0., 0., 0.],
              "quadratic_damping_linear": [0., 0., 0.],
              "negative_velocity_linear_damping": [4., 0., 0.],
              "negative_velocity_quadratic_damping": [2., 0., 0.]}
    f = tmp_path/"model.json"
    f.write_text(json.dumps({"direction_test": values}))
    sim = simulator("--engine", engine, "--profile", "direction_test", "--profile-file", str(f))
    hull = sim.model.body("base_link").id
    sim.data.qvel[0] = -.5
    mujoco.mj_forward(sim.model, sim.data)
    sim.steps.run_step(False, publish_ros=False)
    assert sim.data.xfrc_applied[hull, 0] == pytest.approx(2.5)
