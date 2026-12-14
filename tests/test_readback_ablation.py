"""A device mirror must preserve every 59-float observation in tick order."""
import numpy as np
import pytest

from tools.readback_ablation import run_study, validate


def test_validate_readback():
    data = np.zeros((12, 59), dtype=np.float32)
    data[:, 44] = np.arange(1, 13) + 1000
    assert validate(data, 1000) == validate(data.copy(), 1000)
    for col, value in ((44, 1001.), (45, 1.), (58, np.nan)):
        broken = data.copy()
        broken[-1, col] = value
        with pytest.raises(ValueError):
            validate(broken, 1000)


def test_bad_capture_bounds(tmp_path):
    for count, warmup in ((99, 10), (100, 1), (100, 3), (2**24, 2)):
        with pytest.raises(ValueError):
            run_study(tmp_path, count, warmup)
