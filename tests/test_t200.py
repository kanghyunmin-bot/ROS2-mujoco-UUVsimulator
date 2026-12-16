"""Motor regression against pre-extraction ff51c74 and the six-channel plant."""

import numpy as np
import pytest

from bridge.battery import BatteryEstimate
from sim.physics.thruster_voltage import select_supply_voltage


def test_recorded_six_motor_reversal(simulator):
    sim = simulator("--engine", "mujoco")
    motors = sim.thruster_actuator
    motors.thruster_global["reaction_torque_gain"] = .01
    select_supply_voltage(motors.perf_cfg, 10.0)
    motors.surface_height_sampler = lambda x, t: x[2] + 1
    battery = BatteryEstimate(motors)
    # Signed speed, site force, reaction moment about x, total current.
    expected = {
        5: (49.46060153210567, .05958066547383825, .0016851957016811338, 0.),
        16: (811.4333753298338, 2.4412067846322976, .06904775479863645, 1.9320834721112874),
        28: (-1585.9472116342329, -7.601586312270375, -.2150053289522436, 14.289059787150563),
        29: (-2501.2067190322186, -19.791047348339067, -.5597753509120085, 65.49208066481594),
    }
    pulses = (1500, 1475, 1525, 1526, 1660, 1900, 1100, 1100, 1250, 1474, 1500)
    for i, pwm in enumerate(pulses * 3):
        for name in motors.all_thruster_names:
            motors.target[name] = (pwm - 1500) / 400
        motors.update_forces((.0005, .01, .075)[i // len(pulses)], base_id=sim.model.body("base_link").id)
        if i in expected:
            actual = (motors.rotor_rpm["ver_rf"], motors.data.ctrl[0],
                      motors.last_reaction_torque_body[0], battery.sample(i)["current_a"])
            np.testing.assert_allclose(actual, expected[i], rtol=1e-12, atol=1e-13)


def test_no_solver_dependency():
    import os
    import subprocess
    import sys
    from pathlib import Path

    env = dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1] / "uuv_mujoco"))
    subprocess.run([sys.executable, "-c", """
import sys
for name in ('mujoco', 'newton', 'warp', 'rclpy'):
    sys.modules[name] = None
from physics.t200 import T200
assert T200().step(1700, 14.8, .1, 0).power_w > 0
"""], check=True, env=env)


def test_motor_and_six_channel_plant_agree(simulator):
    from physics.t200 import T200

    sim = simulator("--engine", "mujoco")
    a = sim.thruster_actuator
    motor = T200(torque_gain_m=.013, spin=-1)
    battery = BatteryEstimate(a)
    rpm = 0.
    for i, (voltage, pwm) in enumerate(((10, 1475), (12, 1525), (14.8, 1900), (16, 1100),
                                        (20, 1100), (18.3, 1500), (14.8, 1680))):
        select_supply_voltage(a.perf_cfg, voltage)
        for name in a.all_thruster_names:
            a.target[name] = (pwm - 1500.) / 400.
        a.update_forces(.05, base_id=sim.model.body("base_link").id)
        result = motor.step(pwm, voltage, .05, rpm)
        rpm = result.rpm
        assert rpm == pytest.approx(a.rotor_rpm["ver_rf"])
        assert result.thrust_n == pytest.approx(a.force_cmd["ver_rf"])
        assert result.reaction_torque_nm == pytest.approx(.013 * result.thrust_n)
        reading = battery.sample(i)
        assert result.current_a * 6 == pytest.approx(reading["current_a"])
        assert result.power_w * 6 == pytest.approx(reading["power_w"])


def test_submergence_and_opt_in_inflow():
    from physics.t200 import T200
    from sim.physics.thruster_inflow import ThrusterInflowConfig

    motor = T200()
    wet = motor.step(1800, 14.8, .1, 0)
    assert wet == motor.step(1800, 14.8, .1, 0, relative_speed_mps=1.)
    assert motor.step(1800, 14.8, .1, 0, .5).thrust_n == pytest.approx(wet.thrust_n / 2)
    assert motor.step(1800, 14.8, .1, 0, 0.).thrust_n == 0
    enabled = T200(inflow=ThrusterInflowConfig(enabled=True))
    assert 0 < enabled.step(1800, 14.8, .1, 0, 1., .5).thrust_n < wet.thrust_n
    assert motor.step(1100, 14.8, .001, wet.rpm).rpm > 0
    assert motor.step(1100, 14.8, .5, wet.rpm).rpm < 0
    for pwm in (1475, 1500, 1525):
        assert motor.step(pwm, 14.8, 1., 0.).rpm == 0


@pytest.mark.parametrize("values", [(1099, 12, 1, 0), (1901, 12, 1, 0), (1500, 9, 1, 0),
                                    (1550, 12, -1, 0), (1700, 14, 1, float("nan")),
                                    (1600, 16, 1, 0, 1.1)])
def test_invalid_inputs(values):
    from physics.t200 import T200
    with pytest.raises(ValueError):
        T200().step(*values)


@pytest.mark.parametrize("quat", [(1., 0., 0., 0.), (.3, .4, -.7, .1)])
def test_fixed_mount_cache_matches_world_wrench(simulator, quat):
    """Rotation, COM offset, signed PWM and reaction torque share one frame."""
    import mujoco

    sim = simulator("--engine", "mujoco")
    a = sim.thruster_actuator
    base = sim.model.body("base_link").id
    sim.data.qpos[:3] = [1.2, -2., -.7]
    sim.data.qpos[3:7] = np.array(quat) / np.linalg.norm(quat)
    mujoco.mj_forward(sim.model, sim.data)
    assert len(a._fixed_mounts) == len(a.all_thruster_names) == 6
    a.thruster_global["reaction_torque_gain"] = .014
    a.yaw_torque_scale = 1.15
    a.target.update(zip(a.all_thruster_names, [.6, -.6, -.35, .4, .65, -.7]))
    a.update_forces(.03, base_id=base)
    fields = ("last_force_body", "last_torque_body", "last_reaction_torque_body",
              "last_reaction_torque_world")
    cached = [getattr(a, key).copy() for key in fields]
    a._fixed_mounts.clear()
    a.update_forces(0., base_id=base)
    for key, expected in zip(fields, cached):
        np.testing.assert_allclose(getattr(a, key), expected, atol=1.e-12, rtol=0.)


def test_batch_preserves_scalar_rotor_force_and_wrench(simulator):
    sim = simulator("--engine", "mujoco", "--profile", "bluerov2_cad")
    motors = sim.thruster_actuator
    motors.thruster_global["reaction_torque_gain"] = .011
    names = motors.all_thruster_names
    assert len(names) == 6
    motors.thruster_direct_scale[names[1]] = .83
    motors.thruster_tau_down[names[3]] = .013
    rng = np.random.default_rng(216)
    commands = np.vstack(([1475, 1525, 1474, 1526, 1900, 1100],
                          [1526, 1474, 1525, 1475, 1100, 1900],
                          rng.integers(950, 2051, (128, 6))))
    base = sim.model.body("base_link").id

    def step(dt, batch):
        motors._batch_rotors = batch
        motors.update_forces(dt, base_id=base)
        return (motors.rotor_rpm.copy(), motors.state.copy(), motors.last_static_force_n.copy(),
                motors.force_cmd.copy(), motors.data.ctrl.tobytes(), motors.last_force_body.tobytes(),
                motors.last_torque_body.tobytes(), motors.last_reaction_torque_body.tobytes(),
                motors.last_reaction_torque_world.tobytes())

    for i, pulses in enumerate(commands):
        select_supply_voltage(motors.perf_cfg, (10., 14.8, 20., 17.2)[i % 4])
        motors.thruster_global["command_limit"] = .76 if i % 3 == 2 else 1.
        for name, pulse in zip(names, pulses, strict=True):
            motors.target[name] = (pulse - 1500.) / 400.
        dt = (.01, .075, .0005, 0.)[i % 4]
        rpm, state = motors.rotor_rpm.copy(), motors.state.copy()
        expected = step(dt, False)
        motors.rotor_rpm.clear()
        motors.rotor_rpm.update(rpm)
        motors.state.update(state)
        assert step(dt, True) == expected
