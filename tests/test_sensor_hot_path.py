"""Protect the reference single-ray and local sensor contracts during optimization."""
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from bridge.ping360_beam_model import angle_grad_to_rad, beam_directions_local, raycast
from bridge.ping360_config import Ping360Config
from bridge.ping360_profile_hits import iter_beam_returns
from bridge.sitl_json_sender_validation import sitl_json_payload_is_finite
from sim.runtime.sitl_servo_pwm import copy_scaled_commands_to_targets, sitl_pwm_to_norm


def test_moving_sonar_matches_individual_ray_intersections(simulator):
    sim = simulator("--engine", "mujoco")
    model, data = sim.model, sim.data
    sid = model.site("ping360_site").id
    base = model.body("base_link").id
    config = Ping360Config()
    group = np.array([1, 1, 1, 0, 0, 0], dtype=np.uint8)
    for q in ([1., 0., 0., 0.], [.3, -.2, .1, -.4]):
        data.qpos[3:7] = q / np.linalg.norm(q)
        mujoco.mj_forward(model, data)
        for count in (3, 5):
            config.horizontal_ray_count = count
            for angle in (0, 17, 94, 190, 238, 399):
                for cutoff in (.3, 6.):
                    actual = list(iter_beam_returns(model=model, data=data, site_id=sid, base_body_id=base,
                        geomgroup=group, config=config, settings=SimpleNamespace(effective_range_m=cutoff),
                        angle_grad=angle))
                    expected = []
                    for ray, w in beam_directions_local(config, angle_grad_to_rad(angle)):
                        direction = data.site_xmat[sid].reshape(3, 3) @ ray
                        dist, gid = raycast(model=model, data=data, origin=data.site_xpos[sid],
                            direction=direction / np.linalg.norm(direction), geomgroup=group,
                            base_body_id=base, cutoff=cutoff)
                        if dist is not None and config.min_range_m <= dist <= cutoff:
                            expected.append((dist, gid, w))
                    np.testing.assert_allclose(actual, expected, rtol=0., atol=1.e-11)


def test_json_nonfinite_vectors_and_timestamps():
    row = {"timestamp": 0., "imu": {"gyro": [0.]*3, "accel_body": [0.]*3},
           "velocity": [0.]*3, "position": [1.]*3, "quaternion": [1., 0., 0., 0.], "attitude": [0.]*3}
    assert sitl_json_payload_is_finite(row)
    for field in [row["imu"]["gyro"], row["imu"]["accel_body"], row["velocity"],
                  row["position"], row["quaternion"], row["attitude"]]:
        field[1] = float("inf")
        assert not sitl_json_payload_is_finite(row)
        field[1] = 0.
    row["timestamp"] = float("nan")
    assert not sitl_json_payload_is_finite(row)


def test_signed_pwm_and_scalar_saturation():
    assert [sitl_pwm_to_norm(n) for n in (0, 65535, 1000, 1350, 1500, 1720, 2000)] == pytest.approx(
        [0., 0., -1., -.375, 0., .55, 1.])
    targets = {}
    copy_scaled_commands_to_targets(targets=targets, commands={"a": -.8, "b": .2}, thruster_names="abc", scale=2.)
    assert targets == dict(a=-1., b=.4, c=0.)
