"""Synthetic checks for small immersed inertia and relative-flow loads."""

from types import SimpleNamespace

import numpy as np
import pytest

from physics.hull import diagonal_wrench, inertia_diagnostics
from physics.hydrodynamics_math import added_mass_coriolis
from sim.runtime.underwater_hydrodynamics_custom import apply_custom_hydrodynamics


def test_small_immersed_added_mass_remains_continuous_and_matches_matrix():
    velocity = np.array([1., -0.5, 0.25, 0.1, -0.2, 0.3])
    acceleration = np.array([2., 1., -3., 0.5, 0.25, -0.5])
    base_mass = np.array([2., 3., 4., 0.5, 0.6, 0.7])
    zeros = np.zeros(6)
    for immersion in (0., 1.e-12, 2.5e-10, 5.e-10, 1.e-9):
        mass = base_mass * immersion
        matrix = np.diag(mass)
        expected = -(matrix @ acceleration + added_mass_coriolis(matrix, velocity) @ velocity)
        actual = diagonal_wrench(velocity, acceleration, zeros, zeros, mass)
        np.testing.assert_allclose(actual, expected, rtol=1.e-12, atol=1.e-24)


def test_current_relative_drag_rotates_into_world_and_is_passive():
    angle = 0.7
    rotation = np.array([[np.cos(angle), -np.sin(angle), 0.],
                         [np.sin(angle), np.cos(angle), 0.], [0., 0., 1.]])
    current = np.array([0.5, -0.2, 0.1])
    linear_velocity = np.array([1.0, -0.4, 0.2])
    relative = np.r_[linear_velocity - rotation.T @ current, [0.2, -0.1, 0.4]]
    hydro = SimpleNamespace(surface_heave_damping=0., water_current_world=current,
                            added_mass_diag=np.zeros(6), linear_damping_diag=np.arange(1., 7.),
                            quadratic_damping_diag=np.arange(2., 8.), heave_damping_scale=1.)
    runtime = SimpleNamespace(hydrodynamics=hydro, data=SimpleNamespace(xfrc_applied=np.zeros((1, 6))), base_id=0)
    scales = SimpleNamespace(added_mass_diag=np.ones(6), linear_damping_diag=np.ones(6),
                             quadratic_damping_diag=np.ones(6))
    apply_custom_hydrodynamics(runtime, base_rot=rotation, lin_vel_body=linear_velocity,
                               rel_lin_vel_world=rotation @ relative[:3], nu_rel_body=relative,
                               rel_acc_body=np.zeros(6), coefficient_scales=scales, submerged=1.)
    expected = -hydro.linear_damping_diag * relative - hydro.quadratic_damping_diag * abs(relative) * relative
    np.testing.assert_allclose(runtime.data.xfrc_applied[0, :3], rotation @ expected[:3])
    np.testing.assert_allclose(runtime.data.xfrc_applied[0, 3:], rotation @ expected[3:])
    np.testing.assert_allclose(runtime.last_flow_world, current - rotation @ linear_velocity)
    assert expected @ relative < 0.


def test_coupled_added_inertia_diagnostics_and_power():
    matrix = np.diag([2., 3., 4., .5, .6, .7])
    matrix[0, 4] = matrix[4, 0] = .2
    rigid = np.diag([10., 11., 12., 2., 3., 4.])
    effective, radius = inertia_diagnostics(rigid, matrix)
    np.testing.assert_allclose(effective, rigid + matrix)
    assert 0. < radius < 1.
    velocity = np.array([1., -.4, .2, .3, -.1, .5])
    coriolis = added_mass_coriolis(matrix, velocity)
    np.testing.assert_allclose(coriolis + coriolis.T, 0., atol=1.e-14)
    assert velocity @ coriolis @ velocity == pytest.approx(0., abs=1.e-14)
    unstable = rigid * 1.1
    assert inertia_diagnostics(rigid, unstable)[1] > 1.
