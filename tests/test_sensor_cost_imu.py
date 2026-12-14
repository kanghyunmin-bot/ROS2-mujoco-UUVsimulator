"""Lock seeded IMU samples and runtime config replacement before optimization."""
from dataclasses import asdict, replace
import hashlib
import json

import pytest

from bridge.imu_sensor_model import ImuSensorConfig, ImuSensorModel


def values():
    config = ImuSensorConfig(seed=481, nominal_rate_hz=400.)
    model = ImuSensorModel(config)
    results = []
    times = (0., .0025, .005, .005, .012, 1.0)
    for i, stamp in enumerate(times):
        results.append(asdict(model.sample((.7, .1, -.3, .2), (i*.13, -.23, .7),
                                           (i*.19, 8., -1.2), sample_time_s=stamp)))
    model.reset(481)
    results.append(asdict(model.sample((1., 0., 0., 0.), (.1, .2, .3), (0., 0., 9.81), sample_time_s=.1)))
    # Config is public and can be replaced without resetting stochastic state.
    model.config = replace(config, nominal_rate_hz=100., gyro_quantization_rad_s=(0., .002, .001),
                           accel_saturation_mps2=(1., 2., 3.), gyro_constant_bias_rad_s=(.01, -.02, .03))
    results.append(asdict(model.sample((.1, .2, .3, .4), (.1, .2, .3), (3., -3., 4.), sample_time_s=.12)))
    return results


def test_seeded_samples_match_frozen_reference():
    # Includes every sample field and subsequent RNG draws; roundoff below 1e-12 is ignored.
    def rounded(value):
        if isinstance(value, float):
            return round(value, 12)
        if isinstance(value, (tuple, list)):
            return [rounded(x) for x in value]
        if isinstance(value, dict):
            return {key: rounded(item) for key, item in value.items()}
        return value
    data = json.dumps(rounded(values()), sort_keys=True, separators=(",", ":"))
    assert hashlib.sha256(data.encode()).hexdigest() == "c2b35036a2115f7ad0b8168d34b6843831621da309ba282b0d01c5fb375a1049"


def test_config_change_and_backwards_time_still_checked():
    model = ImuSensorModel()
    model.sample((1., 0., 0., 0.), (0., 0., 0.), (0., 0., 9.81), sample_time_s=1.)
    with pytest.raises(ValueError, match="backwards"):
        model.sample((1., 0., 0., 0.), (0., 0., 0.), (0., 0., 9.81), sample_time_s=.9)
