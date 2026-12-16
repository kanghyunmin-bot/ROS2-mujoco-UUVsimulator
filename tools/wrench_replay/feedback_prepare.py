"""Generate Standard6 T200 forces and a per-step native feedback reference."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import time

_entry = time.monotonic_ns()

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / 'uuv_mujoco')]
from physics.t200 import T200
from tools.wrench_replay import feedback_timing as trace
from tools.wrench_replay.feedback_common import read, wrench


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    scene = ROOT / 'uuv_mujoco/scenes/bluerov2_research_pool_scene.xml'
    profile = ROOT / 'uuv_mujoco/config/sim_profiles_bluerov2.json'
    profiles = json.loads(profile.read_text())
    cfg = {**profiles['bluerov2_standard'], **profiles['bluerov2_cfd']}
    model = mj.MjModel.from_xml_path(str(scene))
    hull = model.body('base_link').id
    com, inertia = model.body_ipos[hull].copy(), model.body_inertia[hull].copy()
    mass = float(model.body_subtreemass[hull])
    sites = model.actuator_trnid[:, 0]
    if model.nu != 6 or not np.all(model.actuator_trntype == mj.mjtTrn.mjTRN_SITE):
        raise ValueError('requires the six-site Standard vehicle')
    np.testing.assert_allclose(model.site_quat[sites], np.tile([1.,0.,0.,0.], (6,1)))
    np.testing.assert_allclose(model.actuator_gear[:,3:], 0.)
    np.testing.assert_allclose(model.body_iquat[hull], [1.,0.,0.,0.])
    if any(cfg['added_mass_linear']+cfg['added_mass_angular']):
        raise ValueError('comparison does not support added mass')
    arms = model.site_pos[sites] - com
    axes = model.actuator_gear[:,:3].copy()
    linear = np.array(cfg['linear_damping_linear']+cfg['linear_damping_angular'])
    quadratic = np.array(cfg['quadratic_damping_linear']+cfg['quadratic_damping_angular'])
    lever = model.site('cob_site').pos - com
    dt, count, voltage, gravity = .0005, 2000, 14.8, abs(float(model.opt.gravity[2]))
    lift = mass * gravity * cfg['buoyancy_scale']
    motor = T200()
    rpm = np.zeros(6)
    records, commands = [], []
    for k in range(count):
        t = k*dt
        # Six distinct bounded pulses include reversal and nonzero yaw loads.
        pwm = 1500. + 180.*np.sin(2*np.pi*(.7+np.arange(6)*.13)*t + np.arange(6)*.53)
        results = [motor.step(float(p), voltage, dt, float(r)) for p,r in zip(pwm,rpm)]
        rpm = np.array([r.rpm for r in results])
        thrust = np.array([r.thrust_n for r in results])
        force = axes * thrust[:,None]
        records.append(np.r_[force.sum(axis=0), np.cross(arms,force).sum(axis=0)])
        commands.append(np.r_[t,pwm,rpm,thrust])
    current = [.2,-.1,.05]
    header = ' '.join(map(str,(count,dt,mass,*inertia)))
    with (output/'loads.txt').open('x') as f:
        for row in (header, ' '.join(map(str,current)), ' '.join(map(str,linear)),
                    ' '.join(map(str,quadratic)), ' '.join(map(str,(*lever,lift,mass*gravity)))):
            f.write(row+'\n')
        np.savetxt(f, records, fmt='%.17g')
    with (output/'motors.csv').open('x', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['time_s']+[f'{name}_{i}' for name in ('pwm_us','rpm','thrust_n') for i in range(6)])
        writer.writerows(commands)
    values = read(output/'loads.txt')
    px = mj.MjModel.from_xml_string(f'''<mujoco><option gravity="0 0 0" timestep="{dt}" integrator="implicit"/><worldbody><body><freejoint/><inertial pos="0 0 0" mass="{mass}" diaginertia="{' '.join(map(str,inertia))}"/></body></worldbody></mujoco>''')
    state = mj.MjData(px)
    rows=[]
    samples = trace.begin()
    trace.mark(samples)
    started = time.perf_counter()
    for force in values['motors']:
        mj.mj_kinematics(px,state)
        rotation = state.xmat[1].reshape(3,3)
        quat = (*state.qpos[4:7],state.qpos[3])
        f, tau = wrench(quat,state.qvel[:3],rotation@state.qvel[3:6],force,values['current'],
                        values['linear'],values['quadratic'],values['lever'],values['lift'],values['weight'])
        state.xfrc_applied[1] = [*f,*tau]
        mj.mj_step(px,state)
        mj.mj_kinematics(px,state)
        omega=state.xmat[1].reshape(3,3)@state.qvel[3:6]
        rows.append(np.r_[state.time,state.qpos[:3],state.qpos[4:7],state.qpos[3],state.qvel[:3],omega])
        trace.mark(samples)
    elapsed = time.perf_counter() - started
    trace.finish(samples, output/'native.txt', _entry)
    print("MuJoCo", count, "steps in", elapsed, "s")
    np.savetxt(output/'native.txt', rows)
    manifest = dict(steps=count,dt_s=dt,mass_kg=mass,diagonal_kg_m2=inertia.tolist(),
                    loads_sha256=digest(output/'loads.txt'),native_sha256=digest(output/'native.txt'),
                    motor_sha256=digest(output/'motors.csv'),scene_sha256=digest(scene),profile_sha256=digest(profile),
                    timestamp_utc=datetime.now(timezone.utc).isoformat(),
                    scope='Reduced submerged rigid body. Identical body-axis damping and T200 forcing based on each engine state. No native hydrodynamics, SITL, sensors or rendering.',
                    notes=['Mass includes six visual rotors, rotor inertias omitted equally.',
                           'CFD diagonal profile is experimental. No added mass, inflow, contact or free surface.',
                           'T200 is a standalone production model; PWM is synthetic, time constants are priors.'])
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    prepare(p.parse_args().output)
