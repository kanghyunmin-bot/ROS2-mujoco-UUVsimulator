"""Check heave initialization, profile bounds, and angular error signs."""
from copy import deepcopy

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools import refit_heave as fit


def test_pressure_slope_is_causal_and_world_up_in_rotated_body():
    t = np.arange(21) * .1
    rpy = [.24, -.8, 1.3]
    pressure = 105000. + fit.cal.replay.RHO * fit.cal.replay.G * .37 * t
    pressure[t > 1.] += 20000.
    streams = {"pressure2": np.column_stack((t, pressure)), "attitude": np.array([[1., *rpy]])}
    velocity = fit.heave_velocity(streams, 1.)
    np.testing.assert_allclose(Rotation.from_euler("xyz", rpy).apply(velocity), [0., 0., -.37], atol=1e-14)
    np.testing.assert_array_equal(fit.heave_velocity(streams, .3), np.zeros(3))


def test_attitude_shortest_path_and_rpy_sign():
    a = np.array([[0., 0., 0., np.pi-.01], [10., 0., 0., np.pi-.01]])
    q = Rotation.from_euler("xyz", [0., 0., -np.pi+.02]).as_quat()
    result = fit.attitude_errors([[10., *q[[3, 0, 1, 2]]]], a, 0.)
    np.testing.assert_allclose(result, [[10., 0., 0., .03, .03]], atol=1e-12)


def test_refit_grid_changes_only_registered_parameters():
    grid = fit.grid()
    prior, seed = grid["prior"]
    assert len(grid) == 29 and not seed and grid["prior_seeded"] == (prior, True)
    for name, (candidate, seeded) in grid.items():
        if name in ("prior", "standard"):
            continue
        assert seeded
        p = deepcopy(candidate)
        for key in ("linear_damping_linear", "quadratic_damping_linear"):
            assert p[key][2] >= 0.
            p[key][2] = prior[key][2]
        for side in ("ver_lf", "ver_rf"):
            gains = p["thruster_direct_gain_scales"]
            base = prior["thruster_direct_gain_scales"][side]
            assert .9*base <= gains[side] <= 1.1*base
            gains[side] = base
        assert abs(p["buoyancy_scale"] - prior["buoyancy_scale"]) <= .0051
        p["buoyancy_scale"] = prior["buoyancy_scale"]
        assert p == prior


def test_reject_partial_or_nonfinite_search_and_regression_trial():
    with pytest.raises(ValueError, match="Incomplete"):
        fit.choose({"standard": {"objective": .1}})
    with pytest.raises(ValueError, match="nonfinite"):
        fit.choose({k: {"objective": np.nan} for k in fit.grid()})
    with pytest.raises(ValueError, match="outside"):
        fit.training_task((None, None, "prior", "7m", False))


def test_statistics_keep_signed_bias_and_population_spread():
    from tools.refit_report import _stats
    stats = _stats(np.array([0., -1., -2., 1.]))
    assert stats["n"] == 4 and stats["bias"] == -.5
    assert stats["rmse"] == pytest.approx(np.sqrt(1.5))
    assert stats["abs_p95"] == pytest.approx(1.85)
    assert stats["std"]**2 + stats["bias"]**2 == pytest.approx(stats["rmse"]**2)


def test_reject_repeated_or_missing_window_before_plotting(tmp_path):
    from tools.refit_report import _traces
    rows = [{"trial": t, "index": index} for t in fit.cal.EVALUATION for index in range(3)]
    rows[-1] = rows[-2]
    with pytest.raises(ValueError, match="twelve"):
        list(_traces(tmp_path, rows))
