"""Physical invariants for the registered BlueROV2 Standard CAD approximation."""
import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.vehicle_trial import load_plant


def setup_hull(profile="bluerov2_cad"):
    _, initial, _, setup, _, _ = load_plant(["--headless", "--engine", "mujoco", "--profile", profile])
    return initial, setup.physics.underwater_wrench_runtime


def test_cad_separates_four_floats_from_open_motor_wells():
    initial, runtime = setup_hull()
    geometry = runtime.hydrodynamics.displacement_hull
    boxes = [s for s in geometry.solids if s.shape == "box"]
    assert {(np.sign(p.center[0]), np.sign(p.center[1])) for p in boxes} == {
        (-1., -1.), (-1., 1.), (1., -1.), (1., 1.)}
    for p in boxes:
        assert abs(p.center[1]) - p.size[1] >= .060
        for name in ("thr_ver_lf", "thr_ver_rf"):
            motor = initial.model.site(name).pos
            gap = np.maximum(np.abs(p.center[:2] - motor[:2]) - p.size[:2], 0)
            assert np.linalg.norm(gap) >= .048
    assert .007 < geometry.volume < .011
    assert abs(geometry.center[1]) < 1.e-6
    assert geometry.submerged(np.zeros(3), np.eye(3), -.10)[0] == 0.
    assert geometry.submerged(np.zeros(3), np.eye(3), .15)[0] == pytest.approx(1.)


def test_tilted_cad_complement_and_volume_moments():
    _, runtime = setup_hull()
    hull = runtime.hydrodynamics.displacement_hull
    rotations = [(0., 0.), (.29, -.13), (1.e-7, -1.e-7), (.4, .7)]
    for angles in rotations:
        rot = Rotation.from_euler('xy', angles).as_matrix()
        inverse = np.diag([1., -1., -1.]) @ rot
        previous = 0.
        for height in np.linspace(-.33, .33, 81):
            f, c = hull.submerged(np.zeros(3), rot, height)
            g, d = hull.submerged(np.zeros(3), inverse, -height)
            assert previous - 1e-9 <= f <= 1. + 1e-12
            assert f + g == pytest.approx(1., abs=2e-7)
            np.testing.assert_allclose(f * (rot.T @ c) + g * (inverse.T @ d), hull.center, atol=3e-7)
            previous = f


@pytest.mark.parametrize("axis", [0, 1])
def test_cad_restores_roll_and_pitch_and_preserves_submerged_trim(simulator, axis):
    results = []
    for profile in ("bluerov2_standard", "bluerov2_cad"):
        sim = simulator("--profile", profile, "--engine", "newton-mujoco")
        d = sim.data
        d.qpos[2] = -1.
        d.qpos[3:7] = np.roll(Rotation.from_rotvec(.16 * np.eye(3)[axis]).as_quat(), 1)
        mj.mj_forward(sim.model, d)
        for _ in range(300):
            sim.steps.run_step(False, publish_ros=False)
        assert d.ncon == 0 and d.qvel[3 + axis] < 0.
        assert abs(d.qpos[4 + axis]) < np.sin(.08)
        results.append(np.r_[d.qpos[:7], d.qvel[:6]])
    np.testing.assert_allclose(*results, rtol=1.e-6, atol=1.e-7)


def test_cad_profile_picks_open_frames_and_shrouds_only_for_standard_pool():
    initial, _ = setup_hull()
    assert initial.model.geom("cad_frame_port_0").bodyid[0] == 1
    assert initial.model.geom("cad_shroud_ver_rf_0").bodyid[0] == 1
    stock, _ = setup_hull("bluerov2_standard")
    assert stock.model.geom("frame_port").bodyid[0] == 1


def test_compiled_partial_waterline_matches_independent_scalar_clip():
    from physics.displacement import DisplacementHull

    _, runtime = setup_hull()
    hull = runtime.hydrodynamics.displacement_hull
    reference = DisplacementHull(hull.solids)
    assert hull.prepared.device.is_cpu
    rng = np.random.default_rng(123)
    for _ in range(80):
        origin = rng.uniform(-.15, .15, 3)
        rotation = Rotation.random(random_state=rng).as_matrix()
        f, c = hull.submerged(origin, rotation, 0.)
        f0, c0 = reference.submerged(origin, rotation, 0.)
        assert f == pytest.approx(f0, abs=2.e-8)
        np.testing.assert_allclose(f * c, f0 * c0, atol=1.e-8, rtol=1.e-8)


def test_cad_cuda_graph_keeps_floor_collision_and_recovers(tmp_path):
    import warp as wp
    from tools.vehicle_trial import run
    if not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    directory = tmp_path / "floor"
    metrics = run(directory, "newton-mujoco", "floor", 1, .1, "bluerov2_cad",
                  ("--device", "cuda", "--cuda-graph"))
    assert metrics["contact_steps"] > 0
    state = np.load(directory / "trace.npz")["state"]
    assert state[:, 3].min() > -4.94
    assert abs(state[-1, 10]) < .15
