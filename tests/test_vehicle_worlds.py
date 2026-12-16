"""Small free-water checks for independent CUDA worlds and graph replay."""
import numpy as np
import pytest
import warp as wp

from tools.vehicle_worlds import setup

pytestmark = pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA unavailable")


def advance(runner, count):
    for _ in range(count):
        runner.advance(1)
    wp.synchronize_device(runner.plant.device)


def body_state(plant):
    return plant.state.body_q.numpy()[plant.ids], plant.state.body_qd.numpy()[plant.ids]


def test_world_reset_matches_fresh_counterfactual_and_does_not_change_peers():
    reset, _ = setup(3, 45, graph=False)
    fresh, _ = setup(3, 45, graph=False)
    seeds = np.array([710, 710, 710], np.int32)
    reset.seeds.assign(seeds)
    fresh.seeds.assign(seeds)
    advance(reset, 8)
    before_pose, before_velocity = body_state(reset.plant)
    reset.reset_world(1)
    wp.synchronize_device(reset.plant.device)
    after_pose, after_velocity = body_state(reset.plant)
    np.testing.assert_array_equal(after_pose[[0, 2]], before_pose[[0, 2]])
    np.testing.assert_array_equal(after_velocity[[0, 2]], before_velocity[[0, 2]])
    advance(reset, 24)
    advance(fresh, 24)
    position, velocity = body_state(reset.plant)
    expected_pos, expected_vel = body_state(fresh.plant)
    np.testing.assert_allclose(position[0], position[2], rtol=0, atol=1.e-6)
    np.testing.assert_allclose(velocity[0], velocity[2], rtol=0, atol=1.e-6)
    np.testing.assert_allclose(position[1], expected_pos[1], rtol=0, atol=1.e-6)
    np.testing.assert_allclose(velocity[1], expected_vel[1], rtol=0, atol=1.e-6)
    np.testing.assert_allclose(reset.plant.motors.rpm.numpy()[1], fresh.plant.motors.rpm.numpy()[1], atol=1.e-4)
    np.testing.assert_array_equal(reset.plant.ticks.numpy(), [32, 24, 32])
    with pytest.raises(ValueError, match="nonzero"):
        reset.reset_world(0)


@pytest.mark.parametrize("graph_steps", [1, 2, 5])
def test_graph_and_regular_repeat_seeded_commands(graph_steps):
    captured, _ = setup(2, 731, graph_steps=graph_steps, graph=True)
    regular, _ = setup(2, 731, graph_steps=graph_steps, graph=False)
    for _ in range(25 // graph_steps):
        captured.advance()
        regular.advance()
    if 25 % graph_steps:
        captured.advance(25 % graph_steps)
        regular.advance(25 % graph_steps)
    for runner in (captured, regular):
        wp.synchronize_device(runner.plant.device)
    actual, actual_velocity = body_state(captured.plant)
    expected, expected_velocity = body_state(regular.plant)
    np.testing.assert_allclose(actual, expected, atol=1.e-6, rtol=0)
    np.testing.assert_allclose(actual_velocity, expected_velocity, atol=1.e-6, rtol=0)
    np.testing.assert_allclose(captured.plant.motors.rpm.numpy(), regular.plant.motors.rpm.numpy(), atol=1.e-4)
    np.testing.assert_array_equal(captured.plant.targets.numpy(), regular.plant.targets.numpy())
    np.testing.assert_array_equal(captured.plant.ticks.numpy(), [25, 25])
    assert not np.array_equal(captured.plant.targets.numpy()[0], captured.plant.targets.numpy()[1])


def test_per_world_current_does_not_change_other_worlds():
    runner, _ = setup(3, 17, graph=False)
    runner.seeds.assign(np.array([101, 101, 101], np.int32))
    current = np.zeros((3, 3), np.float32)
    current[2, 0] = .3
    runner.plant.hull.currents.assign(current)
    advance(runner, 24)
    position, velocity = body_state(runner.plant)
    np.testing.assert_allclose(position[0], position[1], rtol=0, atol=1.e-6)
    np.testing.assert_allclose(velocity[0], velocity[1], rtol=0, atol=1.e-6)
    assert abs(float(velocity[2, 0] - velocity[0, 0])) > 1.e-5


def test_cad_shared_schedule_matches_cpu_and_separate_reset(tmp_path):
    from tools.vehicle_worlds import run
    from tools.vehicle_worlds_cpu import run as cpu_run
    from tools.blue_world_check import compare

    config = dict(worlds=3, seed=731, graph_steps=5, profile="bluerov2_cad")
    result = run(tmp_path / "all", steps=43, **config)
    assert result["contact_points"] == [0]*3
    cpu = cpu_run(tmp_path / "cpu", 3, 43, 731, 0., tmp_path / "all", profile="bluerov2_cad")
    assert cpu["command_sha256"] == result["command_sha256"]
    assert all(x["position_error_m"] < .01 for x in cpu["endpoint_comparison"])
    run(tmp_path / "reset", steps=43, reset_world=1, reset_step=21, **config)
    run(tmp_path / "fresh", steps=22, **config)
    results = compare(tmp_path / "all", tmp_path / "reset", fresh=tmp_path / "fresh")
    assert all(r["within_limits"] for r in results)
    with pytest.raises(ValueError, match="fresh reference"):
        compare(tmp_path / "all", tmp_path / "reset")
