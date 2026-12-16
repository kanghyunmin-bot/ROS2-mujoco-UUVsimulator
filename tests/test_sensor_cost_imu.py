"""Lock seeded IMU samples and runtime config replacement before optimization."""
from dataclasses import asdict, replace
import hashlib
import json

import numpy as np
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


def test_seeded_samples_and_rng_state_match_unbatched_reference():
    """Check the exact original values and RNG state through irregular ticks and reset."""
    config = ImuSensorConfig(seed=9876, nominal_rate_hz=400.)
    model, reference = ImuSensorModel(config), ImuSensorModel(config)

    class UnbatchedNormal:
        def __init__(self, rng):
            self.rng = rng

        def normal(self, *, size):
            assert size == (7, 3)
            return np.stack([self.rng.normal(size=3) for _ in range(7)])

    def check(stamp, quat, gyro, accel):
        reference._rng = UnbatchedNormal(reference._rng)
        sample = model.sample(quat, gyro, accel, sample_time_s=stamp)
        assert sample == reference.sample(quat, gyro, accel, sample_time_s=stamp)
        reference._rng = reference._rng.rng
        assert model._rng.bit_generator.state == reference._rng.bit_generator.state
        assert type(sample.orientation_wxyz) is tuple
        assert all(type(value) is float for value in sample.orientation_wxyz)
        assert all(type(value) is bool for value in sample.gyro_saturated)

    for i, stamp in enumerate((0., .0025, .005, .005, .012, 1., 2.)):
        check(stamp, (.7, .1, -.3, .2), (i*.13, -.23, .7), (i*.19, 8., -1.2))
    model.reset(481)
    reference.reset(481)
    for stamp in (.1, .1025, .9):
        check(stamp, (1., 0., 0., 0.), (.1, .2, .3), (0., 0., 9.81))


def test_config_change_and_backwards_time_still_checked():
    model = ImuSensorModel()
    model.sample((1., 0., 0., 0.), (0., 0., 0.), (0., 0., 9.81), sample_time_s=1.)
    with pytest.raises(ValueError, match="backwards"):
        model.sample((1., 0., 0., 0.), (0., 0., 0.), (0., 0., 9.81), sample_time_s=.9)


@pytest.mark.parametrize("quantum", [(0., 0., 0.), (.25, .5, .125), (0., .5, .125)])
def test_quantization_axes_and_runtime_config_replacement(quantum):
    config = ImuSensorConfig(
        gyro_scale_cross_axis_matrix=(1., 0., 0., 0., 1., 0., 0., 0., 1.),
        gyro_turn_on_bias_std_rad_s=(0., 0., 0.),
        gyro_bias_instability_std_rad_s=(0., 0., 0.),
        gyro_random_walk_rad_s_per_sqrt_s=(0., 0., 0.),
        gyro_white_noise_density_rad_s_sqrt_hz=(0., 0., 0.),
        gyro_saturation_rad_s=(1., 1., 1.),
        gyro_quantization_rad_s=quantum,
    )
    model = ImuSensorModel(config)
    truth = np.array([1.4, -.62, .12])
    clipped = np.clip(truth, -1., 1.)
    expected = tuple(round(value / step) * step if step else value for value, step in zip(clipped, quantum))
    first = model.sample((1., 0., 0., 0.), truth, (0., 0., 0.), sample_time_s=0.)
    assert first.angular_velocity_rad_s == expected
    assert first.gyro_saturated == (True, False, False)
    model.config = replace(config, gyro_quantization_rad_s=(0., 0., 0.))
    second = model.sample((1., 0., 0., 0.), truth, (0., 0., 0.), sample_time_s=.0025)
    assert second.angular_velocity_rad_s == tuple(clipped)


def test_clipping_and_quantization_preserve_shared_arrays():
    from bridge.imu_sensor_model import _saturate_and_quantize

    values = np.array([.125, -.375, 2.])
    limits = np.ones(3)
    steps = np.full(3, .25)
    for array in (values, limits, steps):
        array.setflags(write=False)
    result, saturated = _saturate_and_quantize(values, limits, steps, None)
    np.testing.assert_array_equal(result, [0., -.5, 1.])
    np.testing.assert_array_equal(saturated, [False, False, True])


def test_gyro_and_accel_retain_independent_bias_clocks_and_axes():
    """Compare each row to a separate three-axis recurrence across clock changes."""
    import math

    config = ImuSensorConfig(
        seed=341, nominal_rate_hz=400.,
        gyro_bias_correlation_time_s=1.3, accel_bias_correlation_time_s=4.5,
        gyro_quantization_rad_s=(0., .5, 0.), accel_quantization_mps2=(.125, 0., .25),
        gyro_saturation_rad_s=(.4, 2., 3.), accel_saturation_mps2=(10., 12., 4.),
    )
    model = ImuSensorModel(config)
    inputs = (np.array([.81, -.25, .6]), np.array([1., -2., 9.81]))
    axes = ("gyro", "accel")
    for seed in (341, 6122):
        model.reset(seed)
        rng = np.random.default_rng(seed)
        turn_on = (rng.normal(0., config.gyro_turn_on_bias_std_rad_s),
                   rng.normal(0., config.accel_turn_on_bias_std_mps2))
        rng.normal(0., config.attitude_turn_on_bias_std_rad)
        drift = [np.zeros(3), np.zeros(3)]
        walk = [np.zeros(3), np.zeros(3)]
        last = None
        for j, stamp in enumerate((0., .0025, .0025, .05, .5, 1.)):
            # Enter and leave the common time-constant path without a reset.
            tau = 1.3 if 2 <= j <= 3 else 4.5
            model.config = replace(config, accel_bias_correlation_time_s=tau)
            actual = model.sample((1., 0., 0., 0.), *inputs, sample_time_s=stamp)
            dt = 1 / 400 if last is None else max(stamp - last, 1e-12)
            last = stamp
            draws = [rng.normal(size=3) for _ in range(7)]
            assert rng.bit_generator.state == model._rng.bit_generator.state
            for row, (channel, unit, truth) in enumerate(zip(axes, ("rad_s", "mps2"), inputs)):
                def field(name):
                    return np.asarray(getattr(model.config, f"{channel}_{name}_{unit}"))

                phi = math.exp(-dt / (1.3 if row == 0 else tau))
                drift[row] = (phi * drift[row] + field("bias_instability_std")
                              * math.sqrt(max(0., 1. - phi * phi)) * draws[row])
                walk[row] += (np.asarray(getattr(config, f"{channel}_random_walk_{unit}_per_sqrt_s"))
                              * math.sqrt(dt) * draws[2 + row])
                bias = turn_on[row] + drift[row] + walk[row]
                np.testing.assert_array_equal(getattr(actual, f"{channel}_bias_{unit}"), bias)
                matrix = np.asarray(getattr(config, f"{channel}_scale_cross_axis_matrix")).reshape(3, 3)
                white = np.asarray(getattr(config, f"{channel}_white_noise_density_{unit}_sqrt_hz"))
                raw = matrix @ truth + bias + (white / math.sqrt(2 / 400)) * draws[4 + row]
                limit = field("saturation")
                expected = np.clip(raw, -limit, limit)
                step = field("quantization")
                mask = step > 0.
                expected[mask] = np.rint(expected[mask] / step[mask]) * step[mask]
                measured = (actual.angular_velocity_rad_s, actual.linear_acceleration_mps2)[row]
                np.testing.assert_array_equal(measured, expected)
                assert getattr(actual, f"{channel}_saturated") == tuple(abs(raw) > limit)
