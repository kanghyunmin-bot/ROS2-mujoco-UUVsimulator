"""Wrench replay scores compare identical post-step observations without fitting."""
import numpy as np
import pytest

from tools.wrench_replay.score import compare


def trace():
    x = np.zeros((4, 14))
    x[:, 0] = np.arange(1, 5) * .0005
    x[:, 7] = 1.
    return x


def test_scores_respect_quaternion_sign_and_vector_norm():
    a, b = trace(), trace()
    b[:, 7] = -1.
    b[:, 1:4] = [0., 3., 4.]
    b[:, 8] = -2.
    row = compare(a, b, 4, .0005)
    assert row["com_position_m"] == 5.
    assert row["vertical_m"] == 4.
    assert row["com_velocity_mps"] == 2.
    assert row["attitude_rad"] == 0.


def test_never_interpolate_misaligned_clocks_or_missing_samples():
    a, b = trace(), trace()
    with pytest.raises(ValueError):
        compare(a, b[:-1], 4, .0005)
    b[1, 0] = b[0, 0]
    with pytest.raises(AssertionError):
        compare(a, b, 4, .0005)
    b = trace()
    b[1, 7] = .5
    with pytest.raises(AssertionError):
        compare(a, b, 4, .0005)
    b[1, 7] = np.nan
    with pytest.raises(ValueError):
        compare(a, b, 4, .0005)
