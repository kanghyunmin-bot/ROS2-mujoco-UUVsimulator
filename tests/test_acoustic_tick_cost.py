"""Check repeated acoustic geometry without reusing noise or velocity data."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from bridge.dvl_a50_sensor_model import A50SensorModel
from bridge.ping360_profile_noise import apply_nearfield_fade
from bridge.ros2_dvl_sensor_runtime import _rotation_matrix


def test_rank_is_reused_only_for_the_same_valid_beams():
    model = A50SensorModel()
    with patch.object(np.linalg, "matrix_rank", wraps=np.linalg.matrix_rank) as rank:
        samples = [model.sample((i / 10, 0., .1), 3., time_of_validity_us=i * 100000,
                                forced_dropout_beams=missing)
                   for i, missing in enumerate([(), (), (1,), (1,), (2,), ()])]
    assert rank.call_count == 3
    assert all(s.velocity_valid for s in samples)
    assert samples[0].measured_velocity_frd_mps != samples[1].measured_velocity_frd_mps


def test_fade_reuses_weights_and_handles_changed_resolution():
    original = np.linspace
    with patch.object(np, "linspace", wraps=np.linspace) as create:
        for width, bins in ((.007, 29), (.007, 29), (.011, 19)):
            noise = np.full(60, 3.)
            apply_nearfield_fade(noise, settings=SimpleNamespace(range_resolution_m=width))
            np.testing.assert_array_equal(noise[:bins], 3. * original(0., 1., bins))
            assert (noise[bins:] == 3.).all()
    assert create.call_count <= 2


def test_rotation_validation_rechecks_mutable_mounts_and_attitude():
    matrix = np.eye(3)
    saved = _rotation_matrix(matrix, "mount")
    matrix[0, 1] = 1.01e-5
    with pytest.raises(ValueError, match="orthonormal"):
        _rotation_matrix(matrix, "mount")
    matrix[0, 1] = .99e-5
    np.testing.assert_array_equal(_rotation_matrix(matrix, "mount"), matrix)
    np.testing.assert_array_equal(saved, np.eye(3))
    with pytest.raises(ValueError, match="proper"):
        _rotation_matrix(np.diag([-1., 1., 1.]), "mount")
