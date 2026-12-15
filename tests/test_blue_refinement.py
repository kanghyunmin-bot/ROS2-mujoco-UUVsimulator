"""Compare CAD-cover discretizations with the sampled 2 mm surface columns."""
import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.vehicle_trial import load_plant


@pytest.fixture(scope='module')
def hulls():
    from physics.displacement import Solid
    from physics.warp_displacement import CompiledDisplacement
    from sim.physics.blue_displacement import _cover_grid, _vessels, blue_displacement

    _, initial, _, _, _, _ = load_plant(['--headless', '--engine', 'mujoco', '--profile', 'bluerov2_cad'])
    model = initial.model
    default = blue_displacement(model, mj)
    fine = blue_displacement(model, mj, refined=True)
    xs, ys, thickness, lip, step = _cover_grid(model, mj)
    well_x = model.site('thr_ver_lf').pos[0]
    pieces = []
    for i in np.flatnonzero(np.abs(xs - well_x) >= .05 + step / 2):
        for j, y in enumerate(ys):
            height = thickness[i, j]
            if height > 0:
                for side in (-1, 1):
                    pieces.append(Solid('box', np.array([xs[i], side * y, lip + height / 2]), np.eye(3),
                                        np.array([step / 2, step / 2, height / 2])))
    reference = CompiledDisplacement([*_vessels(model, mj), *pieces])
    return model, default, fine, reference


def test_refined_volume_and_motor_wells(hulls):
    model, default, fine, reference = hulls
    assert len(default.solids) == 62
    assert len(fine.solids) == 206
    assert fine.volume == pytest.approx(default.volume, abs=1.e-14)
    assert fine.volume == pytest.approx(reference.volume, abs=1.e-14)
    assert abs(fine.center[1]) < 1.e-12
    for box in (p for p in fine.solids if p.shape == 'box'):
        assert abs(box.center[1]) - box.size[1] >= .060
        for name in ('thr_ver_lf', 'thr_ver_rf'):
            motor = model.site(name).pos
            separation = np.maximum(np.abs(box.center[:2] - motor[:2]) - box.size[:2], 0)
            assert np.linalg.norm(separation) >= .048


def test_refined_partial_immersion_tracks_full_surface_grid(hulls):
    _, default, fine, reference = hulls
    errors = []
    for angles in ((0., 0.), (.29, -.13), (.4, .7), (-.35, .25)):
        rotation = Rotation.from_euler('xy', angles).as_matrix()
        for height in (0., .03, .06, .08, .10, .12, .14):
            baseline, refined, target = [h.submerged(np.zeros(3), rotation, height)
                                         for h in (default, fine, reference)]
            errors.append((abs(baseline[0] - target[0]), abs(refined[0] - target[0]),
                           np.linalg.norm(baseline[0] * baseline[1] - target[0] * target[1]),
                           np.linalg.norm(refined[0] * refined[1] - target[0] * target[1])))
    values = np.asarray(errors)
    print('RMS volume fraction and first-moment errors [m]', np.sqrt(np.mean(values**2, axis=0)))
    assert np.sqrt(np.mean(values[:, 1]**2)) < .8 * np.sqrt(np.mean(values[:, 0]**2))
    assert np.sqrt(np.mean(values[:, 3]**2)) < .8 * np.sqrt(np.mean(values[:, 2]**2))
