"""Regression recordings cannot enter the 30 second selection."""
from copy import deepcopy

import pytest

from tools import blue_horizon_fit as horizon


def score(yaw=1., depth=1., rate=1., contacts=0):
    return dict(yaw_rad=dict(n=15000, rmse=yaw), relative_depth_m=dict(n=1500, rmse=depth),
                yaw_rate_rad_s=dict(n=7500, rmse=rate), contact_steps=contacts)


def test_locked_selection_rejects_contact_and_observable_regressions():
    candidates = dict(baseline=score(), moving=score(.96, .96), contact=score(.1, .1, contacts=1),
                      drift=score(.1, 1.01), yaw=score(1.01, .1), rate=score(.1, .1, rate=1.06))
    assert horizon.choose(candidates) == "moving"
    del candidates["moving"]
    assert horizon.choose(candidates) == "baseline"
    assert horizon.choose({"a": score(), **candidates}) == "baseline"


@pytest.mark.parametrize("invalid", [-1., float("nan"), float("inf")])
def test_reject_invalid_or_unpaired_evidence(invalid):
    with pytest.raises(ValueError):
        horizon.choose(dict(baseline=score(), other=score(invalid)))
    bad = score()
    bad["relative_depth_m"]["n"] -= 1
    with pytest.raises(ValueError):
        horizon.choose(dict(baseline=score(), other=bad))


def test_grid_is_isolated_and_preserves_the_vertical_motors():
    parent = dict(offline_candidate=dict(buoyancy_scale=1., yaw_torque_scale=.4, linear_damping_angular=[1., 2., 3.],
                  linear_damping_linear=[7., 8., 9.], quadratic_damping_linear=[20., 30., 40.],
                  thruster_direct_gain_scales=dict(yaw_rf=1., yaw_lf=.6, yaw_rr=.8,
                                                   yaw_lr=1.2, ver_rf=.5, ver_lf=.7)))
    expected = deepcopy(parent)
    grid = horizon.profiles(parent)
    assert len(grid) == 27
    assert parent == expected == grid["baseline"]
    assert grid["joint-b+0.0050"]["offline_candidate"]["buoyancy_scale"] == 1.005
    assert grid["joint-b-0.0025"]["offline_candidate"]["buoyancy_scale"] == .9975
    for profile in grid.values():
        point = profile["offline_candidate"]
        assert point["thruster_direct_gain_scales"]["ver_rf"] == .5
        assert point["thruster_direct_gain_scales"]["ver_lf"] == .7
        assert point["linear_damping_linear"][:2] == [7., 8.]
    grid["baseline"]["offline_candidate"]["linear_damping_linear"][0] = 99
    assert parent == expected
