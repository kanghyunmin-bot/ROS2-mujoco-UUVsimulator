"""Only the non-actuated center of buoyancy follows the selected load profile."""

import mujoco as mj
import numpy as np
import pytest

from physics.newton_mujoco_step import _validate_import


def test_calibrated_cob_copied_without_relaxing_mount_checks(simulator):
    sim = simulator("--engine", "newton-mujoco", "--profile", "bluerov2_dfki_calibrated")
    src, dst = sim.model, sim.steps.step_runtime.mujoco.solver.mj_model
    idx = src.site("cob_site").id
    assert src.site_pos[idx, 0] != 0.
    np.testing.assert_allclose(src.site_pos[idx], dst.site_pos[idx], atol=2e-6)
    sim.steps.run_step(False, publish_ros=False)
    dst.site_pos[src.site("imu_site").id, 0] += .005
    with pytest.raises(ValueError, match="site_pos"):
        _validate_import(mj, src, dst)
