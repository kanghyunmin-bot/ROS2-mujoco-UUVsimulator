"""Reference and two-lane loads must agree before integration and after resets."""

from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest

from physics import cpu_fluid
from tools.vehicle_trial import load_plant


@pytest.fixture(scope="module")
def library(tmp_path_factory):
    if not sys.platform.startswith("linux") or not shutil.which("g++"):
        pytest.skip("Optional Linux OpenMP build needs g++")
    lib = tmp_path_factory.mktemp("fluid") / "_cpu_fluid.so"
    src = Path(cpu_fluid.__file__).with_suffix(".cpp")
    subprocess.run(["g++", "-std=c++17", "-O3", "-fPIC", "-shared", "-fopenmp",
                    "-fno-fast-math", "-ffp-contract=off", str(src), "-o", str(lib)], check=True)
    return lib


def test_reject_invalid_mode_and_missing_build(tmp_path):
    with pytest.raises(ValueError, match="UUV_FLUID_MODE"):
        cpu_fluid.CpuFluid("auto")
    with pytest.raises(RuntimeError, match="make fluid-cpu"):
        cpu_fluid.CpuFluid("parallel", tmp_path / "absent.so")


@pytest.mark.parametrize("field,value", [("engine", "mujoco"), ("device", "cuda"),
                                         ("profile", "bluerov2_standard")])
def test_reject_other_plants(field, value):
    args = SimpleNamespace(device="cpu", engine="newton-mujoco", profile="bluerov2_cad")
    setattr(args, field, value)
    with pytest.raises(ValueError, match="Standard CAD"):
        cpu_fluid.configure_fluid("parallel", args, None)


def test_parallel_requires_actual_team(library):
    code = """from physics.cpu_fluid import CpuFluid
import sys
try:
    CpuFluid("parallel", sys.argv[1])
except RuntimeError as exc:
    assert "team size" in str(exc)
else:
    raise AssertionError("A reduced team must not silently run the experiment")
"""
    import os
    env = dict(os.environ, OMP_THREAD_LIMIT="1", PYTHONPATH=str(Path(cpu_fluid.__file__).parents[1]))
    subprocess.run([sys.executable, "-c", code, str(library)], check=True, env=env, timeout=15)


@pytest.mark.parametrize("mode,threads", [("serial", 1), ("parallel", 2)])
def test_standard_loads_at_waterline_and_across_time_resets(library, monkeypatch, mode, threads):
    monkeypatch.setenv("UUV_FLUID_MODE", "legacy")
    _, initial, _, setup, _, _ = load_plant(
        ["--headless", "--engine", "mujoco", "--profile", "bluerov2_cad"])
    runtime = setup.physics.underwater_wrench_runtime
    assert runtime.cpu_fluid is None
    hyd = runtime.hydrodynamics
    args = SimpleNamespace(device="cpu", engine="newton-mujoco", profile="bluerov2_cad")
    hyd.added_mass_diag[0] = .25
    with pytest.raises(ValueError, match="zero added mass"):
        cpu_fluid.configure_fluid(mode, args, runtime)
    hyd.added_mass_diag[0] = 0.
    hyd.surface_heave_damping = 1.
    with pytest.raises(ValueError, match="surface_heave_damping"):
        cpu_fluid.configure_fluid(mode, args, runtime)
    hyd.surface_heave_damping = 0.
    hyd.current_field_runtime.field.config.base_velocity_world_mps[:] = [.12, -.08, .04]
    hyd.heave_damping_scale = .73
    native = cpu_fluid.CpuFluid(mode, library)
    assert native.threads == threads
    model, data = initial.model, initial.data
    assert model.nu == 6 and model.opt.timestep == .0005
    rng = np.random.default_rng(418)
    poses = []
    for z in np.linspace(-.4, .4, 41):
        q = rng.normal(size=4)
        poses.append((z, q / np.linalg.norm(q), rng.uniform(-1., 1., 6)))

    def sample(backend):
        runtime.cpu_fluid = backend
        records = []
        for i, (z, q, v) in enumerate(poses):
            data.time = (i % 17) * model.opt.timestep
            data.qpos[:7] = [1., -.4, z, *q]
            data.qvel[:6] = v
            runtime.initial_depth_hold["active"] = i < 2
            mj.mj_forward(model, data)
            runtime.apply(0. if i in (0, 10) else model.opt.timestep)
            records.append(np.concatenate((data.xfrc_applied[runtime.base_id],
                                           runtime.last_buoy_point, runtime.last_buoy_force,
                                           runtime.last_flow_world, runtime.prev_rel_nu_body)))
        return np.stack(records)

    reference = sample(None)
    observed = sample(native)
    assert 0. == reference[-1, 11] < reference[0, 11]
    assert (reference[:, 11] > 0).any() and (reference[:, 11] == 0).any()
    np.testing.assert_array_equal(reference, observed)
    assert reference.tobytes() == observed.tobytes()
