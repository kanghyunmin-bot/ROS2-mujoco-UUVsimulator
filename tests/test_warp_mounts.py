"""Ideal device sensor inputs match independent CPU mount kinematics."""
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import warp as wp

from bridge.rigid_sensors import BodyMotion
from bridge.sensor_runtime import SensorRuntime
from physics.warp_mounts import WarpMounts

SCENE=Path(__file__).resolve().parents[1]/'uuv_mujoco/scenes/bluerov2_research_pool_scene.xml'


@pytest.mark.parametrize('device',['cpu','cuda:0'])
def test_mounts_match_cpu_for_static_rotation_and_random_motion(device):
    if device.startswith('cuda') and not wp.is_cuda_available():
        pytest.skip('CUDA unavailable')
    model=mj.MjModel.from_xml_path(str(SCENE))
    bridge=SensorRuntime(model,lambda *_: None)
    sensor=bridge.sensor_input
    d=WarpMounts(model,device)
    rng=np.random.default_rng(889)
    try:
        for i in range(45):
            data=mj.MjData(model)
            data.qpos[:3]=rng.uniform(-2,2,3)
            quat=Rotation.random(random_state=rng).as_quat()
            data.qpos[3:7]=[quat[3],*quat[:3]]
            data.qvel[:6]=rng.normal(size=6) if i else 0.
            data.qacc[:6]=rng.normal(size=6) if i else 0.
            state=SimpleNamespace(qpos=wp.array(data.qpos.astype(np.float32)[None,:],dtype=float,device=device),
                                  qvel=wp.array(data.qvel.astype(np.float32)[None,:],dtype=float,device=device),
                                  qacc=wp.array(data.qacc.astype(np.float32)[None,:],dtype=float,device=device))
            output=wp.full(59,777.,dtype=float,device=device)
            d.launch(state,output)
            wp.synchronize_device(device)
            value=output.numpy()
            np.testing.assert_array_equal(value[:47],np.full(47,777.))
            # CPU sees the same quantized state transferred by MJWarp.
            data.qpos[:]=state.qpos.numpy()[0]
            data.qvel[:]=state.qvel.numpy()[0]
            data.qacc[:]=state.qacc.numpy()[0]
            result=sensor.capture(data)
            expected=np.r_[result.specific_force_body,result.dvl_velocity_body,result.bar_position_enu,result.bar_velocity_enu]
            np.testing.assert_allclose(value[47:],expected,atol=3e-6,rtol=3e-6)
    finally:
        bridge.shutdown()


def test_sensor_hook_initial_fallback_validation_and_copy():
    model=mj.MjModel.from_xml_path(str(SCENE))
    bridge=SensorRuntime(model,lambda *_: None)
    try:
        source=bridge.sensor_input
        data=mj.MjData(model)
        baseline=source.capture(data)
        source.device_sample=lambda _:None
        np.testing.assert_allclose(source.capture(data).specific_force_body,baseline.specific_force_body)
        values=np.arange(12,dtype=np.float32)
        called=[]
        source.device_sample=lambda time: called.append(time) or values
        result=source.capture(data)
        assert called == [0.]
        np.testing.assert_array_equal(result.specific_force_body,values[:3])
        np.testing.assert_array_equal(result.dvl_velocity_body,values[3:6])
        np.testing.assert_array_equal(result.bar_position_enu,values[6:9])
        np.testing.assert_array_equal(result.bar_velocity_enu,values[9:12])
        values[:]=0.
        assert result.specific_force_body[1] == 1.
        source.device_sample=lambda _:None
        with pytest.raises(ValueError,match='stale'):
            source.capture(data)
        for invalid in (np.zeros(11), np.full(12,np.nan)):
            source.device_sample=lambda _, invalid=invalid: invalid
            with pytest.raises(ValueError,match='Invalid device sensor'):
                source.capture(data)
        source.device_sample=lambda _:np.zeros(12)
        data.qacc[0]=np.nan
        with pytest.raises(ValueError,match='kinematics'):
            source.capture(data)
    finally:
        bridge.shutdown()


def test_missing_mount_and_short_buffer_fail():
    spec=mj.MjSpec.from_file(str(SCENE))
    for sensor in list(spec.sensors):
        spec.delete(sensor)
    spec.delete(spec.site('bar30_site'))
    with pytest.raises(ValueError,match='three rigid sites'):
        WarpMounts(spec.compile(),'cpu')
    model=mj.MjModel.from_xml_path(str(SCENE))
    sensors=WarpMounts(model,'cpu')
    state=SimpleNamespace(qpos=wp.zeros((1,model.nq),dtype=float,device='cpu'),
                          qvel=wp.zeros((1,model.nv),dtype=float,device='cpu'),
                          qacc=wp.zeros((1,model.nv),dtype=float,device='cpu'))
    with pytest.raises(ValueError,match='59 floats'):
        sensors.launch(state,wp.zeros(58,dtype=float,device='cpu'))


def test_cuda_graph_uses_updated_state():
    if not wp.is_cuda_available():
        pytest.skip('CUDA unavailable')
    model=mj.MjModel.from_xml_path(str(SCENE))
    mount=WarpMounts(model,'cuda:0')
    q=np.zeros((1,model.nq),np.float32)
    q[0,3]=1.
    state=SimpleNamespace(qpos=wp.array(q,dtype=float,device='cuda:0'),
                          qvel=wp.zeros((1,model.nv),dtype=float,device='cuda:0'),
                          qacc=wp.zeros((1,model.nv),dtype=float,device='cuda:0'))
    out=wp.zeros(59,dtype=float,device='cuda:0')
    # Compile ahead of capture, then change only the resident qpos.
    mount.launch(state,out)
    wp.synchronize_device('cuda:0')
    with wp.ScopedCapture(device='cuda:0') as capture:
        mount.launch(state,out)
    q[0,2]=-.75
    state.qpos.assign(q)
    wp.capture_launch(capture.graph)
    wp.synchronize_device('cuda:0')
    assert out.numpy()[55] == pytest.approx(-.75+model.site('bar30_site').pos[2],abs=1e-6)
