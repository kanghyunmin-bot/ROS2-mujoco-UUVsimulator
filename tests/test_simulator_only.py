"""End-to-end physics checks, independent of ROS and the competition stack."""

from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1] / "uuv_mujoco"


@pytest.mark.parametrize(("scene", "dt"), [
    ("bluerov2_research_pool_scene.xml", 0.0005),
    ("bluerov2_dfki_scene.xml", 0.001),
])
def test_standard_vehicle_runs_with_six_thrusters(simulator, scene, dt):
    runtime = simulator("--scene", str(ROOT / "scenes" / scene))
    model, data = runtime.model, runtime.data
    assert model.nu == 6
    assert len(runtime.thruster_actuator.all_thruster_names) == 6
    assert model.opt.timestep == pytest.approx(dt)
    assert runtime.controls.ros_bridge_runtime.get() is None
    for _ in range(200):
        runtime.steps.run_step(False, publish_ros=False)
    assert data.time == pytest.approx(200 * dt)
    for array in (data.qpos, data.qvel, data.sensordata, data.qfrc_actuator):
        assert np.isfinite(array).all()
    assert not data.warning.number.any()


def test_headless_entrypoint_works_outside_project_directory(tmp_path):
    subprocess.run(
        [sys.executable, str(ROOT / "run_uuv_mujoco.py"), "--headless", "--steps", "30"],
        cwd=tmp_path, check=True, timeout=25,
    )


def test_explicit_ros2_request_cannot_silently_run_offline():
    from types import SimpleNamespace
    from sim.runtime.ros_bridge_launch_status import handle_ros_bridge_launch_error

    with pytest.raises(SystemExit, match="--ros2 initialization failed"):
        handle_ros_bridge_launch_error(
            SimpleNamespace(sitl=False, ros2=True), ImportError("missing ROS 2")
        )
