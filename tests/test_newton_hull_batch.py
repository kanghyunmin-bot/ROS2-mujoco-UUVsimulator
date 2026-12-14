"""Verify the Newton/Warp interface independently of any solver implementation."""
from types import SimpleNamespace

import numpy as np
import pytest

wp = pytest.importorskip("warp")
from physics.newton_hull_batch import NewtonHullBatch
from sim.physics.distributed_hydrodynamics import DistributedHullHydrodynamics


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_newton_body_indices_com_twist_and_external_moments(device):
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA device unavailable")
    model = SimpleNamespace(world_count=2, body_count=4, device=device,
                            body_world=wp.array([0, 0, 1, 1], dtype=int, device=device),
                            body_com=wp.array([[0, 0, 0], [.02, -.03, .04], [.05, .01, -.02],
                                               [0, 0, 0]], dtype=wp.vec3, device=device))
    patch = dict(name="sealed", position_body_m=[.02, .05, .03], area_m2=.02, normal_body=[0., 0., 1.],
                 volume_share_m3=.001, half_height_m=.1)
    ref = DistributedHullHydrodynamics.from_profile(dict(distributed_hydrodynamics=dict(
        active=True, patches=[patch], calibration_status="fixture", coefficient_provenance="unit test",
        residual_linear_damping=[1., 2., 3., 4., 5., 6.])))
    for bad in ([1, 1], [2, 0], [1, 4], [-1, 2], [1]):
        with pytest.raises(ValueError):
            NewtonHullBatch(ref.config, model, bad)
    bridge = NewtonHullBatch(ref.config, model, [1, 2])
    poses = np.zeros((4, 7), dtype=np.float32)
    poses[:, 6] = 1
    poses[1] = [0, 0, -1, 0, 0, 1, 0]
    twists = np.arange(24, dtype=np.float32).reshape(4, 6) / 100
    initial = np.full((4, 6), .2, dtype=np.float32)
    state = SimpleNamespace(body_q=wp.array(poses, dtype=wp.transform, device=device),
                            body_qd=wp.array(twists, dtype=wp.spatial_vector, device=device),
                            body_f=wp.array(initial.copy(), dtype=wp.spatial_vector, device=device))
    expected = initial.copy()
    for h, rotation in [(1, np.diag([-1., -1., 1.])), (2, np.eye(3))]:
        com = model.body_com.numpy()[h].astype(float)
        v, w = np.split(twists[h].astype(float), 2)
        origin = v - np.cross(w, rotation @ com)
        result = ref.evaluate(body_position_world_m=poses[h, :3], rotation_world_from_body=rotation,
                              linear_velocity_world_mps=origin, angular_velocity_world_radps=w,
                              current_world_mps=np.zeros(3), surface_height_world_m=0.,
                              wrench_reference_position_body_m=com)
        expected[h] += np.r_[result.force_world_n, result.torque_world_nm]
    for _ in range(2):
        state.body_f.assign(initial)
        bridge.apply(state)
        np.testing.assert_allclose(state.body_f.numpy(), expected, rtol=2e-6, atol=1e-6)
