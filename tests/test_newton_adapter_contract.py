"""Contract tests for single-vehicle Newton CPU state and import mapping."""

import mujoco as mj
import numpy as np
import pytest

from physics.newton_mujoco_step import NewtonMuJoCoStep, _validate_import


pytestmark = pytest.mark.skipif(
    not mj.__version__.startswith("4.1."), reason="Newton adapter requires MuJoCo 4.1"
)


@pytest.fixture
def synthetic_vehicle(tmp_path):
    pytest.importorskip("newton")
    scene = tmp_path / "vehicle.xml"
    scene.write_text("""<mujoco>
      <option timestep="0.001" integrator="implicit"/>
      <worldbody>
        <body name="synthetic_hull">
          <freejoint/>
          <inertial pos="0.1 0.02 -0.03" mass="5" diaginertia="1 1.2 1.4"/>
          <geom type="sphere" size="0.2"/>
          <site name="port" pos="0 0.3 0"/>
          <site name="starboard" pos="0 -0.3 0"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="port_motor" site="port" gear="1 0 0 0 0 0"/>
        <motor name="starboard_motor" site="starboard" gear="1 0 0 0 0 0"/>
      </actuator>
    </mujoco>""")
    model = mj.MjModel.from_xml_path(str(scene))
    return model, NewtonMuJoCoStep(mj, model, scene)


def test_synthetic_vehicle_matches_single_native_steps(synthetic_vehicle):
    model, step = synthetic_vehicle
    actual, reference = mj.MjData(model), mj.MjData(model)
    for data in (actual, reference):
        data.qpos[:7] = [0.5, -0.25, 1.0, 0.5, 0.5, -0.5, 0.5]
        data.qvel[:6] = [0.25, -0.04, 0.35, 1.0, -0.1, 0.9]
        data.xfrc_applied[1] = [2, 3, 4, -0.1, 0.2, 0.5]
        mj.mj_forward(model, data)
    for index in range(20):
        command = [2.0, -1.0] if index % 2 else [-0.5, 3.0]
        actual.ctrl[:] = reference.ctrl[:] = command
        mj.mj_step(model, reference)
        step.mj_step(model, actual)
        assert actual.time == pytest.approx((index + 1) * model.opt.timestep)
        np.testing.assert_allclose(actual.qpos, reference.qpos, atol=2e-6)
        np.testing.assert_allclose(actual.qvel, reference.qvel, atol=2e-5)


def test_import_rejects_actuator_mapping_changes(synthetic_vehicle):
    model, step = synthetic_vehicle
    converted = step.solver.mj_model
    converted.actuator_trnid[0, 0] = converted.actuator_trnid[1, 0]
    with pytest.raises(ValueError, match="actuator sites"):
        _validate_import(mj, model, converted)


def test_import_rejects_changed_root_and_body_orientation(synthetic_vehicle):
    model, step = synthetic_vehicle
    converted = step.solver.mj_model
    model.jnt_type[0] = mj.mjtJoint.mjJNT_HINGE
    with pytest.raises(ValueError, match="single free-root"):
        _validate_import(mj, model, converted)
    model.jnt_type[0] = mj.mjtJoint.mjJNT_FREE
    converted.body_quat[1] = [0.5, 0.5, -0.5, 0.5]
    with pytest.raises(ValueError, match="body orientation"):
        _validate_import(mj, model, converted)


def test_adapter_rejects_generalized_external_force(synthetic_vehicle):
    model, step = synthetic_vehicle
    data = mj.MjData(model)
    data.qfrc_applied[0] = 1
    with pytest.raises(ValueError, match="Cartesian loads"):
        step.mj_step(model, data)
