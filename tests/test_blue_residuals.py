"""Paired replay must preserve sample times, depth origin and residual signs."""
import numpy as np
import pytest

from tools.blue_residuals import paired


def test_residuals_require_same_times_and_use_relative_pressure(tmp_path):
    paths = [tmp_path / key for key in ("baseline", "candidate")]
    for path in paths:
        path.mkdir()
        for name in ("attitude", "rates", "pressure"):
            np.savetxt(path / (name + ".csv"), [[0., 3., -1., 2.], [.1, 1., -3., 1.]],
                       delimiter=",", header="time,x,y,z")
    values = paired(*paths, rho_g=2.)
    assert list(values["relative_depth_m"][1]) == [0., -1.]
    assert np.mean(values["pitch_rad"][1]) == -2.
    np.savetxt(paths[1] / "rates.csv", [[0., 3., -1., 2.], [.11, 1., -3., 1.]],
               delimiter=",", header="time,x,y,z")
    with pytest.raises(ValueError, match="Unpaired"):
        paired(*paths, rho_g=2.)
