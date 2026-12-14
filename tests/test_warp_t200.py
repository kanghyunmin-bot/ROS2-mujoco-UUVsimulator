"""Warp T200 tests compare device motors against the production CPU actuator."""
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest
import warp as wp

from physics.warp_t200 import WarpT200
from physics.t200 import _current_pwm
from sim.physics.thruster_force_performance import native_pwm_direction
from sim.physics.thruster_voltage import select_supply_voltage


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_motor_response_matches_production_across_voltages_and_reversal(simulator, device):
    wp.init()
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    sim = simulator("--engine", "mujoco", "--profile", "bluerov2_cfd")
    actuator = sim.thruster_actuator
    data, model = sim.data, sim.model
    base = model.body("base_link").id
    data.qpos[2] = -1.
    mujoco.mj_forward(model, data)
    xyz = data.xpos[base]
    q = data.xquat[base]
    pose = np.r_[xyz, q[1:], q[0]].astype(np.float32).reshape(1, 7)
    state = SimpleNamespace(body_q=wp.array(pose, dtype=wp.transform, device=device),
                            body_qd=wp.zeros(1, dtype=wp.spatial_vector, device=device))
    ctrl = wp.zeros(model.nu, dtype=wp.float32, device=device)
    control = SimpleNamespace(mujoco=SimpleNamespace(ctrl=ctrl))
    motors = WarpT200(actuator, np.array([0], np.int32), device)
    targets = wp.zeros((1, model.nu), dtype=wp.float32, device=device)
    dt = wp.array(np.array([.0125], np.float32), dtype=wp.float32, device=device)
    currents = wp.zeros(1, dtype=wp.vec3, device=device)
    order = sorted(actuator.actuator_ids, key=actuator.actuator_ids.get)
    for voltage in (10., 14.8, 20.):
        select_supply_voltage(actuator.perf_cfg, voltage)
        motors.voltage.assign(np.array([voltage], np.float32))
        for value in (0., .0625, .2, .8, 1., -.3, -1., 0.):
            for name in order:
                actuator.target[name] = value
            targets.assign(np.full((1, model.nu), value, np.float32))
            actuator.update_forces(.0125, base_id=base)
            motors.launch(state, control, targets, dt, currents)
            wp.synchronize_device(device)
            rpm = np.array([actuator.rotor_rpm[n] for n in order])
            drive = np.array([actuator.state[n] for n in order])
            force = data.ctrl.copy()
            native = [native_pwm_direction(n, actuator.perf_cfg) * actuator.state[n] for n in order]
            amps = np.interp([_current_pwm(v) for v in native], actuator.perf_cfg["pwm"], actuator.perf_cfg["current_a"])
            np.testing.assert_allclose(motors.rpm.numpy()[0], rpm, rtol=1e-4, atol=.05)
            np.testing.assert_allclose(motors.drive.numpy()[0], drive, rtol=1e-4, atol=1e-5)
            np.testing.assert_allclose(motors.force.numpy()[0], force, rtol=1e-4, atol=.002)
            np.testing.assert_allclose(ctrl.numpy(), force, rtol=1e-4, atol=.002)
            np.testing.assert_allclose(motors.amps.numpy()[0], amps, rtol=1e-4, atol=.002)
            np.testing.assert_allclose(motors.power.numpy()[0], amps*voltage, rtol=1e-4, atol=.04)


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_immersion_inflow_reaction_and_cached_step(simulator, device):
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    sim = simulator("--engine", "mujoco", "--profile", "bluerov2_cfd")
    actuator, model, data = sim.thruster_actuator, sim.model, sim.data
    base = model.body("base_link").id
    actuator.thruster_global["inflow_enabled"] = True
    actuator.thruster_global["reaction_torque_gain"] = .012
    actuator.yaw_torque_scale = .8
    flow = np.array([.15, -.1, .06])
    actuator.current_velocity_sampler = lambda position, t: flow
    data.qvel[:3] = [.25, -.12, .09]
    data.qvel[3:6] = [.2, -.3, .4]
    data.qpos[3:7] = [np.cos(.13), np.sin(.13), 0., 0.]
    mujoco.mj_forward(model, data)
    q = data.xquat[base]
    rotation = data.xmat[base].reshape(3, 3)
    angular_world = rotation @ data.qvel[3:6]
    com_velocity = data.qvel[:3] + np.cross(angular_world, rotation @ model.body_ipos[base])
    state = SimpleNamespace(body_q=wp.array(np.r_[data.xpos[base], q[1:], q[0]].astype(np.float32).reshape(1, 7), dtype=wp.transform, device=device),
                            body_qd=wp.array(np.r_[com_velocity, angular_world].astype(np.float32).reshape(1, 6), dtype=wp.spatial_vector, device=device))
    control = SimpleNamespace(mujoco=SimpleNamespace(ctrl=wp.zeros(model.nu, dtype=wp.float32, device=device)))
    targets = wp.zeros((1, model.nu), dtype=wp.float32, device=device)
    motor_dt = wp.array(np.array([.01], np.float32), dtype=wp.float32, device=device)
    currents = wp.array(flow.astype(np.float32).reshape(1, 3), dtype=wp.vec3, device=device)
    motors = WarpT200(actuator, np.array([0], np.int32), device)
    order = sorted(actuator.actuator_ids, key=actuator.actuator_ids.get)
    commands = np.array([.8, -.8, .5, -.5, .7, -.7], dtype=np.float32)
    targets.assign(commands.reshape(1, -1))
    for name, command in zip(order, commands):
        actuator.target[name] = float(command)
    for height in (-.3, -.01, .03, .3):
        data.qpos[2] = height
        mujoco.mj_forward(model, data)
        q = data.xquat[base]
        state.body_q.assign(np.r_[data.xpos[base], q[1:], q[0]].astype(np.float32).reshape(1, 7))
        actuator.update_forces(.01, base_id=base)
        motors.launch(state, control, targets, motor_dt, currents)
        wp.synchronize_device(device)
        np.testing.assert_allclose(motors.force.numpy()[0], data.ctrl, rtol=1e-4, atol=.002)
        np.testing.assert_allclose(motors.reaction_world.numpy()[0], actuator.last_reaction_torque_world,
                                   rtol=1e-4, atol=.0001)
    old_rpm = motors.rpm.numpy().copy()
    old_force = motors.force.numpy().copy()
    motor_dt.assign(np.array([-1.], np.float32))
    targets.assign(np.zeros((1, model.nu), np.float32))
    control.mujoco.ctrl.zero_()
    motors.launch(state, control, targets, motor_dt, currents)
    wp.synchronize_device(device)
    np.testing.assert_array_equal(motors.rpm.numpy(), old_rpm)
    np.testing.assert_array_equal(motors.force.numpy(), old_force)
    np.testing.assert_array_equal(control.mujoco.ctrl.numpy(), old_force[0])
    motor_dt.assign(np.array([0.], np.float32))
    motors.launch(state, control, targets, motor_dt, currents)
    wp.synchronize_device(device)
    np.testing.assert_array_equal(motors.rpm.numpy(), old_rpm)


def test_dynamic_surface_rejected(simulator):
    sim = simulator("--engine", "mujoco")
    sim.thruster_actuator.surface_height_sampler = lambda position, time: 0.
    with pytest.raises(ValueError, match="dynamic surface"):
        WarpT200(sim.thruster_actuator, np.array([0], np.int32), "cpu")


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_multiple_worlds_and_invalid_voltage(simulator, device):
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    sim = simulator("--engine", "mujoco", "--profile", "bluerov2_cfd")
    actuator, model = sim.thruster_actuator, sim.model
    poses = np.array([[0., 0., -1., 0., 0., 0., 1.], [0., 0., -1., 0., 0., 0., 1.]], np.float32)
    state = SimpleNamespace(body_q=wp.array(poses, dtype=wp.transform, device=device),
                            body_qd=wp.zeros(2, dtype=wp.spatial_vector, device=device))
    ctrl = wp.zeros(2*model.nu, dtype=wp.float32, device=device)
    control = SimpleNamespace(mujoco=SimpleNamespace(ctrl=ctrl))
    motors = WarpT200(actuator, np.array([0, 1], np.int32), device)
    targets = wp.array(np.array([[.7]*model.nu, [-.7]*model.nu], np.float32), dtype=wp.float32, device=device)
    dt = wp.array(np.array([.01, .01], np.float32), dtype=wp.float32, device=device)
    current = wp.zeros(2, dtype=wp.vec3, device=device)
    motors.launch(state, control, targets, dt, current)
    wp.synchronize_device(device)
    result = motors.force.numpy()
    assert np.all(result[0] > 0.) and np.all(result[1] < 0.)
    np.testing.assert_array_equal(ctrl.numpy(), result.reshape(-1))
    motors.voltage.assign(np.array([14., 30.], np.float32))
    motors.launch(state, control, targets, dt, current)
    wp.synchronize_device(device)
    assert np.all(np.isnan(ctrl.numpy()[model.nu:]))
    assert np.all(motors.invalid.numpy()[1] == 1)
    assert np.all(motors.invalid.numpy()[0] == 0)


def test_cuda_graph_replays_motor_state_with_updated_command(simulator):
    if not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    device = "cuda:0"
    sim = simulator("--engine", "mujoco", "--profile", "bluerov2_cfd")
    actuator, count = sim.thruster_actuator, sim.model.nu
    state = SimpleNamespace(body_q=wp.array(np.array([[0., 0., -1., 0., 0., 0., 1.]], np.float32), dtype=wp.transform, device=device),
                            body_qd=wp.zeros(1, dtype=wp.spatial_vector, device=device))
    targets = wp.array(np.full((1, count), .7, np.float32), dtype=wp.float32, device=device)
    dt = wp.array(np.array([.01], np.float32), dtype=wp.float32, device=device)
    currents = wp.zeros(1, dtype=wp.vec3, device=device)
    captured = WarpT200(actuator, np.array([0], np.int32), device)
    regular = WarpT200(actuator, np.array([0], np.int32), device)
    first = SimpleNamespace(mujoco=SimpleNamespace(ctrl=wp.zeros(count, dtype=wp.float32, device=device)))
    second = SimpleNamespace(mujoco=SimpleNamespace(ctrl=wp.zeros(count, dtype=wp.float32, device=device)))
    captured.launch(state, first, targets, dt, currents)
    regular.launch(state, second, targets, dt, currents)
    wp.synchronize_device(device)
    with wp.ScopedCapture(device=device) as capture:
        captured.launch(state, first, targets, dt, currents)
    for command in (.3, -.8, -.8, 0.):
        targets.assign(np.full((1, count), command, np.float32))
        wp.capture_launch(capture.graph)
        regular.launch(state, second, targets, dt, currents)
    wp.synchronize_device(device)
    np.testing.assert_allclose(captured.rpm.numpy(), regular.rpm.numpy(), atol=1.e-5)
    np.testing.assert_allclose(first.mujoco.ctrl.numpy(), second.mujoco.ctrl.numpy(), atol=1.e-5)


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
@pytest.mark.parametrize("inflow", [False, True])
def test_batched_voltage_immersion_reversal_sweep(simulator, device, inflow):
    from itertools import product
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA unavailable")
    sim = simulator("--engine", "mujoco", "--profile", "bluerov2_cfd")
    actuator, model, data = sim.thruster_actuator, sim.model, sim.data
    actuator.thruster_global["inflow_enabled"] = inflow
    flow = np.array([.3, -.15, .1])
    actuator.current_velocity_sampler = lambda position, time: flow
    base = model.body("base_link").id
    order = sorted(actuator.actuator_ids, key=actuator.actuator_ids.get)
    commands = (-1., -.5, -.0625, -.05, 0., .05, .0625, .25, .5, .75, 1.)
    cases = list(product((10., 12., 14.8, 18., 20.), (-.08, 0., .08), (0., .005, .025), commands))
    expected_force, expected_rpm, expected_amps = [], [], []
    poses = np.zeros((len(cases), 7), np.float32)
    poses[:, 6] = 1.
    target = np.empty((len(cases), model.nu), np.float32)
    dt = np.empty(len(cases), np.float32)
    voltage = np.empty(len(cases), np.float32)
    for i, (v, height, delta, command) in enumerate(cases):
        select_supply_voltage(actuator.perf_cfg, v)
        data.qpos[2] = height
        mujoco.mj_forward(model, data)
        for name in order:
            actuator.rotor_rpm[name] = 500.
            actuator.target[name] = command
        actuator.update_forces(delta, base_id=base)
        expected_force.append(data.ctrl.copy())
        expected_rpm.append([actuator.rotor_rpm[n] for n in order])
        native = [actuator.state[n] * native_pwm_direction(n, actuator.perf_cfg) for n in order]
        expected_amps.append(np.interp([_current_pwm(x) for x in native], actuator.perf_cfg["pwm"], actuator.perf_cfg["current_a"]))
        poses[i, 2] = height
        target[i] = command
        dt[i], voltage[i] = delta, v
    state = SimpleNamespace(body_q=wp.array(poses, dtype=wp.transform, device=device),
                            body_qd=wp.zeros(len(cases), dtype=wp.spatial_vector, device=device))
    ctrl = wp.zeros(len(cases)*model.nu, dtype=wp.float32, device=device)
    motors = WarpT200(actuator, np.arange(len(cases), dtype=np.int32), device)
    motors.rpm.assign(np.full((len(cases), model.nu), 500., np.float32))
    motors.voltage.assign(voltage)
    motors.launch(state, SimpleNamespace(mujoco=SimpleNamespace(ctrl=ctrl)),
                  wp.array(target, dtype=wp.float32, device=device), wp.array(dt, dtype=wp.float32, device=device),
                  wp.array(np.tile(flow, (len(cases), 1)).astype(np.float32), dtype=wp.vec3, device=device))
    wp.synchronize_device(device)
    np.testing.assert_allclose(motors.rpm.numpy(), expected_rpm, rtol=1e-4, atol=.05)
    np.testing.assert_allclose(motors.force.numpy(), expected_force, rtol=1e-4, atol=.002)
    np.testing.assert_allclose(motors.amps.numpy(), expected_amps, rtol=1e-4, atol=.002)
