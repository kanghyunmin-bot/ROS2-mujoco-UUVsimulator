"""Passive, sensor-free checks of the installed Standard CAD model on Newton CPU."""
from contextlib import redirect_stdout
import json
import sys
import time
from unittest.mock import patch

import numpy as np

from tools.vehicle_trial import DT, PLANT, load_plant, runtime_options


def coast(scenario, dt, *, duration=1.0):
    """Subdivide only this offline model for a sensitivity check before solver import."""
    sys.path.insert(0, str(PLANT))
    from sim.runtime import model_runtime_setup as runtime

    if dt not in (DT, DT/2) or scenario not in ("rest", "decay", "entry", "floor"):
        raise ValueError("Expected a passive CAD scenario at the reference or half step")

    def use_step(model, **_):
        model.opt.timestep = dt

    options = ["--headless", "--engine", "newton-mujoco", "--profile", "bluerov2_cad",
               "--thruster-loop-hz", "100", *runtime_options(scenario)]
    with patch.object(runtime, "_apply_timestep_override", use_step), redirect_stdout(sys.stderr):
        _, initial, _, setup, steps, _ = load_plant(options)
        m, d = initial.model, initial.data
        plant = setup.physics.sitl_servo_runtime
        plant.on_packet([1500]*6)
        if not initial.initial_depth_runtime.release("passive check") or m.opt.timestep != dt or m.nu != 6:
            raise RuntimeError("Unexpected release, timestep or actuator count")
        hyd = setup.physics.underwater_wrench_runtime.hydrodynamics
        mass = float(m.body_mass[1])
        inertia = m.body_inertia[1]
        if not np.allclose(m.body_iquat[1], [1., 0., 0., 0.]) or np.any(inertia <= 0):
            raise ValueError("Expected aligned positive principal inertias")
        states, energy, contact = [], [], 0
        start = d.time
        for i in range(round(duration / dt)+1):
            if i % round(.01 / dt) == 0:
                states.append(np.r_[d.qpos[:7], d.qvel[:6]])
                vel = d.qvel[:3] + d.xmat[1].reshape(3, 3) @ np.cross(d.qvel[3:6], m.body_ipos[1])
                energy.append(.5*(mass*np.dot(vel, vel) + np.dot(inertia, d.qvel[3:6]**2)))
            if i == round(duration/dt):
                break
            plant.last_wall["value"] = time.monotonic()
            steps.run_step(False, publish_ros=False)
            contact += int(d.ncon > 0)
        if abs(d.time - start - duration) > 1.e-8 or not np.isfinite(states).all():
            raise ValueError("Invalid passive trace")
    stats = dict(dt_s=dt, duration_s=duration, contact_steps=contact, initial_j=energy[0],
                 final_j=energy[-1], peak_j=max(energy), start_z_m=states[0][2], end_z_m=states[-1][2],
                 end_vz_m_s=states[-1][9], mass_kg=mass, principal_kg_m2=inertia.tolist(),
                 added_mass_diag=hyd.added_mass_diag.tolist(), sealed_shape_m3=hyd.displacement_hull.volume)
    return np.array(states), stats


def motor_geometry():
    """Check the Standard replay and station assemblies in the same body frame."""
    sys.path.insert(0, str(PLANT))
    import mujoco

    from sim.physics.blue_collision import SCENES, resolve_cad_scene

    def describe(scene):
        m = mujoco.MjModel.from_xml_path(str(resolve_cad_scene(SCENES / scene)))
        if m.nu != 6:
            raise ValueError("Expected six T200 actuators")
        records = []
        for index in range(m.nu):
            motor = m.actuator(index)
            site = m.site(int(motor.trnid[0]))
            if site.name != "thr_" + motor.name or int(site.bodyid[0]) != m.body("base_link").id:
                raise ValueError("Unexpected thruster attachment")
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, site.quat)
            axis = rotation.reshape(3, 3) @ motor.gear[:3]
            if not np.isclose(np.linalg.norm(axis), 1.):
                raise ValueError("Unexpected thruster axis")
            records.append(dict(channel=index + 1, name=motor.name, position_m=site.pos.tolist(),
                                force_axis_flu=axis.tolist()))
        return records

    pool = describe("bluerov2_research_pool_scene.xml")
    if pool != describe("bluerov2_dfki_scene.xml"):
        raise ValueError("Station and recording motor geometry differ")
    return pool


def compare():
    results = {}
    for name in ("rest", "decay", "entry", "floor"):
        a, normal = coast(name, DT)
        b, refined = coast(name, DT/2)
        delta = np.linalg.norm(a[:, :3] - b[:, :3], axis=1)
        results[name] = dict(reference=normal, half=refined, peak_position_m=max(delta),
                             position_rmse_m=np.sqrt(np.mean(delta**2)))
    results["motors"] = motor_geometry()
    return results


if __name__ == "__main__":
    print(json.dumps(compare(), indent=2, allow_nan=False))
