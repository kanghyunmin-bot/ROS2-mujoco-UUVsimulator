"""Shared helpers for recorded PWM replay using the simulator's native physics."""

from __future__ import annotations

import hashlib
import os
import sys
from pathlib import Path

import numpy as np

RUNTIME = Path(__file__).resolve().parents[1]


def sha256(path: Path) -> str:
    """Return a file digest without loading a large trajectory into memory."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while data := stream.read(1024 * 1024):
            digest.update(data)
    return digest.hexdigest()


def validate_pwm_rows(rows: np.ndarray, *, motor_count: int) -> None:
    """Check received times [s] and active PWM commands [µs], preserving disabled values."""
    if rows.ndim != 2 or rows.shape[1] != 1 + motor_count or not len(rows):
        raise ValueError(f"Expected time and exactly {motor_count} PWM channels")
    if not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError("PWM observations must be finite and strictly time ordered")
    pwm = rows[:, 1:]
    disabled = (pwm == 0) | (pwm == 65535)
    if not np.all(disabled | ((pwm >= 800) & (pwm <= 2200))):
        raise ValueError("Unsupported PWM command; refusing silent clipping")
    if not np.array_equal(pwm, np.rint(pwm)):
        raise ValueError("PWM observations must contain integer microseconds")


def create_runtime(args):
    """Use the same setup, raw-PWM conversion, actuator and physics step as the GUI."""
    sys.path.insert(0, str(RUNTIME))
    import run_uuv_mujoco as runner

    profile = runner.load_runner_profile_setup(
        args, env_get=os.environ.get, env_flag=runner._env_flag
    )
    assert profile.plant_replay_direct_rcout
    initial = runner.load_runner_initial_setup(
        args=args, mujoco_module=runner.mujoco, sim_profile=profile.sim_profile,
        uuv_run_mode=profile.uuv_run_mode, env_float=runner._env_float,
        env_flag=runner._env_flag, env_get=os.getenv,
        to_float_array=runner._to_float_array, to_float_matrix=runner._to_float_matrix,
    )
    controls = runner.create_runtime_control_bridge_setup(
        args=args, model=initial.model, data=initial.data,
        initial_depth_hold=initial.initial_depth_hold,
        initial_depth_runtime=initial.initial_depth_runtime,
        initial_runtime_state=initial.initial_runtime_state,
        water_surface_z=initial.water_surface_z,
        scene_fluid_density=initial.scene_fluid_density,
        base_origin_world=initial.base_origin_world,
        bar30_depth_now_m=initial.bar30_depth_now_m,
        world_qpos_adr=initial.world_qpos_adr,
        env_flag=runner._env_flag, env_float=runner._env_float,
    )
    assert controls.ros_bridge_runtime.get() is None
    physics = runner.create_runner_physics_setup(
        args=args, mujoco_module=runner.mujoco, np_module=np,
        config_dir=runner.CONFIG_DIR, sim_profile=profile.sim_profile,
        perf_cfg=profile.perf_cfg, initial_setup=initial, control_setup=controls,
        plant_replay_direct_rcout=True, env_float=runner._env_float,
        env_flag=runner._env_flag, to_float_array=runner._to_float_array, log=print,
    )
    steps = runner.create_runner_step_setup(
        args=args, mujoco_module=runner.mujoco, initial_setup=initial,
        control_setup=controls, physics_setup=physics, plant_replay_direct_rcout=True,
    )
    return runner, initial, controls, physics, steps, profile
