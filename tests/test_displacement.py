"""Analytic waterline checks and a separate synthetic two-pontoon hull."""

import numpy as np
import pytest
import mujoco as mj

from physics.displacement import DisplacementHull, Solid
from sim.physics.displacement_geometry import displacement_geometry


def roll(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


@pytest.mark.parametrize("shape,size,volume,center", [
    ("sphere", [1.], 4*np.pi/3, -.375), ("box", [.2, .5, 1.], .8, -.5),
    ("cylinder", [.5, 1.], np.pi/2, -.5)])
def test_half_and_whole(shape, size, volume, center):
    hull = DisplacementHull([Solid(shape, np.zeros(3), np.eye(3), np.array(size))])
    assert hull.volume == pytest.approx(volume)
    fraction, point = hull.submerged(np.zeros(3), np.eye(3), 0.)
    assert fraction == pytest.approx(.5)
    np.testing.assert_allclose(point, [0., 0., center])
    for z, expected in ((-3., 1.), (3., 0.)):
        assert hull.submerged(np.array([0., 0., z]), roll(.3), 0.)[0] == expected


def test_disk_and_oblique_box_moments():
    cylinder = Solid("cylinder", np.zeros(3), roll(np.pi/2), np.array([.5, 1.]))
    volume, centroid = cylinder.wet(np.array([0., 0., 1.]), 0.)
    assert volume == pytest.approx(np.pi/4)
    assert centroid[2] == pytest.approx(-2/(3*np.pi))
    box = Solid("box", np.zeros(3), np.eye(3), np.ones(3))
    v, p = box.wet(np.ones(3)/np.sqrt(3), -1/np.sqrt(3))
    assert v == pytest.approx(8/6)
    np.testing.assert_allclose(p, [-.5]*3, atol=1e-12)


def test_dynamic_center_and_continuity_for_two_pontoons():
    hull = DisplacementHull([Solid("box", np.array([0., y, 0.]), np.eye(3), np.array([.5, .1, .1]))
                             for y in (-.3, .3)])
    for angle in (.18, -.18):
        f, p = hull.submerged(np.zeros(3), roll(angle), 0.)
        assert f == pytest.approx(.5)
        assert p[1] * angle < 0.
        heights = np.linspace(-.22, .22, 501)
        wet = [hull.submerged(np.zeros(3), roll(angle), h) for h in heights]
        loads = np.array([[v, v * c[1]] for v, c in wet])
        assert np.min(np.diff(loads[:, 0])) >= -1e-12
        assert np.max(np.abs(np.diff(loads, axis=0))) < .005


def test_sealed_pool_geometries_and_newton(simulator):
    sim = simulator("--profile", "bluerov2_displacement", "--engine", "newton-mujoco")
    model, data = sim.model, sim.data
    for invalid in (["pool_floor"], ["missing"], ["foam_port"]*2):
        with pytest.raises(ValueError):
            displacement_geometry(model, mj, invalid)
    data.qpos[2] = -.12
    data.qpos[3:7] = [np.cos(.1), np.sin(.1), 0., 0.]
    mj.mj_forward(model, data)
    sim.steps.run_step(False, publish_ros=False)
    force = data.xfrc_applied[model.body("base_link").id]
    assert 0. < force[2] < 98.
    assert force[3] < 0.
    # At the origin waterline only the low battery and part of the tube
    # remain wet. The moment changes sign as the upper foam clears the water.
    data.qpos[2] = 0.
    data.qvel[:] = 0.
    mj.mj_forward(model, data)
    sim.steps.run_step(False, publish_ros=False)
    assert data.xfrc_applied[1, 3] > 0.
    assert data.time == pytest.approx(.001)


def test_partial_pitch_sweep_and_analytic_sphere_cap():
    solid = Solid("sphere", np.zeros(3), np.eye(3), np.ones(1))
    volume, center = solid.wet(np.array([0., 0., 1.]), -.5)
    assert volume == pytest.approx(np.pi * .5**2 * (1 - .5/3))
    assert center[2] == pytest.approx(-.675)
    hull = DisplacementHull([Solid("box", np.zeros(3), np.eye(3), np.array([.4, .1, .1]))])
    for angle in (.3, -.3):
        c, s = np.cos(angle), np.sin(angle)
        r = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
        fraction, point = hull.submerged(np.zeros(3), r, 0.)
        assert fraction == pytest.approx(.5)
        assert point[0] * angle > 0.


def test_nearly_dry_horizontal_cylinder_centroid_remains_inside():
    """Thin circular caps must not suffer subtraction cancellation."""
    radius, half_length, height = .041, .122, 1.e-9
    solid = Solid('cylinder', np.zeros(3), roll(np.pi/2), np.array([radius, half_length]))
    volume, center = solid.wet(np.array([0., 0., 1.]), -radius + height)
    assert volume > 0.
    assert -radius <= center[2] <= -radius + height
    # A small circular segment has centroid at approximately 3/5 of the
    # cap height from the bottom tangent.
    assert center[2] == pytest.approx(-radius + .6*height, abs=height*.01)
