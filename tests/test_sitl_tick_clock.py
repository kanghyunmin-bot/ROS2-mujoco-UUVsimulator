"""A nanosecond-scale clock error can be amplified by per-frame integer truncation."""
import numpy as np
import pytest


def drift_ms(steps):
    # ArduSub's JSON backend adds a double delta to an integer microsecond count.
    previous = 0.
    count = 0
    for stamp in steps[::5]:
        count = int(count + (float(stamp) - previous) * 1e6)
        previous = float(stamp)
    return previous * 1000 - count / 1000


def test_six_hundred_second_json_clock():
    raw = np.cumsum(np.full(1_200_000, .0005))
    assert drift_ms(raw) > 150.
    from physics.sitl_clock import tick_time

    # Repeated addition is corrected at each integration, before sensor sampling.
    state = 0.
    for index in range(len(raw)):
        state = raw[index] = tick_time(state + .0005)
    ns = np.rint(raw[::20] * 1e9).astype(np.int64)
    assert np.all(np.diff(ns) == 10_000_000)
    assert drift_ms(raw) < 10.
    assert state == 600.


def test_clock_preserves_off_grid_origins_and_rewinds():
    from physics.sitl_clock import tick_time

    assert tick_time(.00075) == .00075
    assert tick_time(3.0005 + 1e-13) == 3.0005
    assert tick_time(0.) == 0.
    assert np.isnan(tick_time(float("nan")))
    assert tick_time(float("inf")) == float("inf")
