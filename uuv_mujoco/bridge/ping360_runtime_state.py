"""Mutable runtime state owned by the Ping360 simulator lifecycle."""

from __future__ import annotations

from copy import copy
from dataclasses import dataclass, field

import numpy as np

from .ping360_history import Ping360History
from .ping360_settings import build_effective_settings
from .ping360_sweep import Ping360SweepState
from .ping360_types import Ping360Config, Ping360EffectiveSettings


@dataclass
class Ping360RuntimeState:
    geomgroup: np.ndarray
    rng: np.random.Generator
    sweep: Ping360SweepState
    settings: Ping360EffectiveSettings
    history: Ping360History
    _config: dict | None = field(default=None, init=False, repr=False, compare=False)
    _settings: Ping360EffectiveSettings | None = field(default=None, init=False, repr=False, compare=False)


def create_ping360_runtime_state(config: Ping360Config) -> Ping360RuntimeState:
    settings = build_effective_settings(config)
    geomgroup = np.ones(6, dtype=np.uint8)
    geomgroup[5] = 0
    runtime = Ping360RuntimeState(
        geomgroup=geomgroup,
        rng=np.random.default_rng(360),
        sweep=Ping360SweepState(),
        settings=settings,
        history=Ping360History(settings.number_of_samples),
    )
    _remember_settings(runtime, config)
    return runtime


def _copy_settings(settings):
    # Both the public settings object and its list can be edited by a caller.
    result = copy(settings)
    result.quality_flags = settings.quality_flags.copy()
    return result


def _remember_settings(runtime, config):
    # Ping360Config has scalar fields and supports in-place edits.
    runtime._config = vars(config).copy()
    runtime._settings = _copy_settings(runtime.settings)


def refresh_ping360_runtime_state(runtime: Ping360RuntimeState, config: Ping360Config) -> bool:
    if runtime._settings is not None and runtime._config == vars(config):
        runtime.settings = _copy_settings(runtime._settings)
    else:
        runtime.settings = build_effective_settings(config)
        _remember_settings(runtime, config)
    return runtime.history.resize(runtime.settings.number_of_samples)


__all__ = [
    "Ping360RuntimeState",
    "create_ping360_runtime_state",
    "refresh_ping360_runtime_state",
]
