"""Build the native runner with real MuJoCo state and no external services."""

from pathlib import Path
import sys
from types import SimpleNamespace

import pytest


@pytest.fixture
def simulator(monkeypatch):
    root = Path(__file__).resolve().parents[1] / "uuv_mujoco"
    monkeypatch.syspath_prepend(str(root))
    import run_uuv_mujoco as runner

    monkeypatch.setenv("UUV_MUJOCO_FAULTHANDLER", "0")
    monkeypatch.delenv("UUV_RUN_MODE", raising=False)
    monkeypatch.delenv("UUV_REMOTE_VIEW_DIR", raising=False)

    def build(*extra_args):
        setup = {}
        monkeypatch.setattr(sys, "argv", [runner.__file__, "--headless", *extra_args])
        monkeypatch.setattr(runner, "run_configured_simulation_loop", setup.update)
        runner.main()
        initial = setup["initial_setup"]
        return SimpleNamespace(
            model=initial.model, data=initial.data, state=initial,
            thruster_actuator=setup["physics_setup"].physics.thruster_actuator_runtime,
            steps=setup["step_setup"], controls=setup["control_setup"],
        )

    return build
