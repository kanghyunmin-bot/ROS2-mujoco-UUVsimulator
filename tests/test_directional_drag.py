"""Signs use body velocity relative to water, opposite the stationary CFD flow."""
from types import SimpleNamespace as NS

import numpy as np
import pytest
from physics.sim_profile_validation import validate_sim_profile
from sim.runtime.underwater_hydrodynamics_custom import apply_custom_hydrodynamics


def test_signed_damping_replaces_each_axis_before_heave_and_immersion_scales():
    hyd = NS(surface_heave_damping=0., water_current_world=np.zeros(3), added_mass_diag=np.zeros(6),
             linear_damping_diag=np.ones(6), quadratic_damping_diag=np.ones(6)*2,
             heave_damping_scale=.25, negative_velocity_damping=np.array([[3.,4.,5.], [6.,7.,8.]]))
    rt = NS(hydrodynamics=hyd, data=NS(xfrc_applied=np.zeros((1, 6))), base_id=0)
    scales = NS(linear_damping_diag=np.ones(6), quadratic_damping_diag=np.ones(6),
                added_mass_diag=np.ones(6))
    for v in (np.array([1., -1., -1., 0., 0., 0.]), np.array([-1., 1., 1., 0., 0., 0.]), np.zeros(6)):
        rt.data.xfrc_applied.fill(0.)
        apply_custom_hydrodynamics(rt, base_rot=np.eye(3), lin_vel_body=v[:3],
            rel_lin_vel_world=v[:3], nu_rel_body=v, rel_acc_body=np.zeros(6),
            coefficient_scales=scales, submerged=.5)
        f = rt.data.xfrc_applied[0, :3]
        np.testing.assert_allclose(f, -.5*v[:3]*np.where(v[:3]<0., [9.,11.,13.], 3.)*[1.,1.,.25])
        assert f @ v[:3] <= 0.
    np.testing.assert_array_equal(hyd.linear_damping_diag, 1.)


def test_directional_coefficients_must_be_paired_and_passive():
    profile = {"negative_velocity_linear_damping": [0., 1., 2.]}
    with pytest.raises(ValueError, match="both"):
        validate_sim_profile(profile)
    profile["negative_velocity_quadratic_damping"] = [0., 1., -1.]
    with pytest.raises(ValueError, match="nonnegative"):
        validate_sim_profile(profile)
    profile["negative_velocity_quadratic_damping"] = [0., 1., 1.]
    validate_sim_profile(profile)
