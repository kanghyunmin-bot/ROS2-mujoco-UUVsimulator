"""Test small, synthetic added mass in the integrated solver, never in deployed defaults."""
import json

import mujoco
import numpy as np
import pytest

from physics.sim_profile_helpers import load_sim_profiles
from pathlib import Path


def build(tmp_path, simulator, engine, mass):
    profiles, warn = load_sim_profiles(Path(__file__).resolve().parents[1]/
                                      "uuv_mujoco/config/sim_profiles_bluerov2.json")
    assert not warn
    profile = {**profiles["bluerov2_standard"], "added_mass_linear": [0., 0., mass],
               "buoyancy_scale": 1.005, "linear_damping_linear": [0.]*3,
               "quadratic_damping_linear": [0.]*3}
    path = tmp_path / f"synthetic-{mass}.json"
    path.write_text(json.dumps({"synthetic": profile}))
    return simulator("--engine", engine, "--profile", "synthetic", "--profile-file", str(path))


@pytest.mark.parametrize("engine", ["mujoco", "newton-mujoco"])
def test_added_mass_slows_heave_without_duplicate_gravity(tmp_path, simulator, engine):
    speeds = []
    for added in (0., 1.):
        sim = build(tmp_path, simulator, engine, added)
        hull = sim.model.body("base_link").id
        mass = sim.model.body_subtreemass[hull]
        for _ in range(150):
            sim.steps.run_step(False, publish_ros=False)
        assert not sim.data.ncon
        speeds.append(float(sim.data.qvel[2]))
    assert 0. < speeds[1] < speeds[0]
    # First step seeds zero acceleration. The small transient decreases as 1/N.
    assert speeds[1]/speeds[0] == pytest.approx(mass/(mass+1.), rel=.005)


@pytest.mark.parametrize("engine", ["mujoco", "newton-mujoco"])
def test_small_synthetic_heave_inertia_at_pool_contact(tmp_path, simulator, engine):
    sim = build(tmp_path, simulator, engine, 1.)
    data = sim.data
    data.qpos[2] = float(np.float32(-4.91))
    data.qvel[2] = -.05
    mujoco.mj_forward(sim.model, data)
    assert data.ncon > 0
    start_height = float(data.qpos[2])
    for _ in range(200):
        sim.steps.run_step(False, publish_ros=False)
        assert np.isfinite(data.qvel).all()
        assert np.isfinite(data.xfrc_applied).all()
    assert data.qpos[2] > start_height
    assert data.time == pytest.approx(200*sim.model.opt.timestep)
