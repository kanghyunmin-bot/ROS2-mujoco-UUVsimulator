"""Contracts for physics rates and unpaced timing measurement."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest

spec = importlib.util.spec_from_file_location(
    "rate_replay", Path(__file__).resolve().parents[1] / "tools/rate_replay.py")
rate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rate)


@pytest.mark.parametrize("hz", [500, 1000, 2000])
def test_test_only_override_sets_exact_physics_rate(hz):
    model = SimpleNamespace(opt=SimpleNamespace(timestep=.001))
    rate.override_timestep(model, hz)
    assert model.opt.timestep == 1. / hz


def test_invalid_rate_cannot_silently_clamp_to_one_khz():
    model = SimpleNamespace(opt=SimpleNamespace(timestep=.001))
    with pytest.raises(ValueError):
        rate.override_timestep(model, 400)


def test_compute_and_loop_intervals_have_separate_budgets():
    timing = rate.timing_summary([.2, .6, .3], .0005,
                                  [0, 800000, 1700000], 2000000)
    assert timing["compute_steps_s"] == pytest.approx(1000 / np.mean([.2, .6, .3]))
    assert timing["loop_steps_s"] == pytest.approx(1500.)
    assert timing["loop_rtf"] == pytest.approx(.75)
    assert timing["compute_budget_exceeded_fraction"] == pytest.approx(1 / 3)
    assert timing["loop_interval_budget_exceeded_fraction"] == 1.
    assert timing["scheduled_deadline_miss"] is None
