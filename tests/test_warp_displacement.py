"""Compare CPU and Warp sealed geometry, including tilted waterline states."""
from pathlib import Path
from types import SimpleNamespace
import json

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import warp as wp

from physics.displacement import DisplacementHull, Solid
from physics.warp_displacement import WarpDisplacement
from sim.physics.displacement_geometry import displacement_geometry

ROOT = Path(__file__).resolve().parents[1]


def pool_hull():
    m = mj.MjModel.from_xml_path(str(ROOT/'uuv_mujoco/scenes/bluerov2_research_pool_scene.xml'))
    profiles = json.loads((ROOT/'uuv_mujoco/config/sim_profiles_bluerov2.json').read_text())
    return displacement_geometry(m, mj, profiles['bluerov2_displacement']['displacement_geoms'])


def poses():
    rows = []
    for a in (0., .3, -.6, 1.5707963267948966):
        for z in np.linspace(-.35, .35, 29):
            rows.append([.1,-.2,z,*Rotation.from_euler('xyz',[a,a/3,-a/4]).as_quat()])
    return np.array(rows,dtype=np.float32)


@pytest.mark.parametrize('device', ['cpu','cuda:0'])
@pytest.mark.parametrize('shape,size', [('box',[.2,.15,.1]),('sphere',[.15]),('cylinder',[.12,.2]),('pool',None)])
def test_device_clipping_matches_cpu(device,shape,size):
    if device.startswith('cuda') and not wp.is_cuda_available():
        pytest.skip('CUDA unavailable')
    hull = pool_hull() if shape == 'pool' else DisplacementHull([
        Solid(shape,np.array([.03,-.02,.01]),Rotation.from_euler('xyz',[.2,-.3,.1]).as_matrix(),np.array(size))])
    samples = poses()
    state = SimpleNamespace(body_q=wp.array(samples,dtype=wp.transform,device=device))
    batch = WarpDisplacement(hull,np.arange(len(samples),dtype=np.int32),0.,device)
    batch.launch(state)
    wp.synchronize_device(device)
    expected = [hull.submerged(row[:3].astype(float),Rotation.from_quat(row[3:]).as_matrix(),0.) for row in samples]
    fractions = batch.fractions.numpy()
    centers = batch.centroids.numpy()
    np.testing.assert_allclose(fractions,[f for f,_ in expected],rtol=1e-4,atol=1e-4)
    np.testing.assert_allclose(centers,[c for _,c in expected],rtol=1e-4,atol=.00025)
    assert np.all(np.isfinite(fractions)) and np.all(np.isfinite(centers))
    assert np.all((fractions>=0)&(fractions<=1))
    for group in fractions.reshape(4,-1):
        assert np.max(np.diff(group)) <= 1e-5


def test_reject_invalid_ids():
    hull=DisplacementHull([Solid('sphere',np.zeros(3),np.eye(3),np.ones(1))])
    for ids in ([],[-1],[1.5]):
        with pytest.raises(ValueError):
            WarpDisplacement(hull,ids,0.,'cpu')


@pytest.mark.parametrize('device', ['cpu','cuda:0'])
def test_compound_random_poses_and_stable_buffer_identity(device):
    if device.startswith('cuda') and not wp.is_cuda_available():
        pytest.skip('CUDA unavailable')
    rng = np.random.default_rng(791)
    n=300
    quat=Rotation.random(n,random_state=rng).as_quat().astype(np.float32)
    pos=np.zeros((n,3),np.float32)
    pos[:,2]=rng.uniform(-.35,.35,n)
    sample=np.column_stack((pos,quat))
    hull=pool_hull()
    batch=WarpDisplacement(hull,np.arange(n,dtype=np.int32),0.,device)
    state=SimpleNamespace(body_q=wp.array(sample,dtype=wp.transform,device=device))
    ptr=batch.centroids.ptr,batch.fractions.ptr
    batch.launch(state)
    wp.synchronize_device(device)
    expected=[hull.submerged(row[:3].astype(float),Rotation.from_quat(row[3:]).as_matrix(),0.) for row in sample]
    np.testing.assert_allclose(batch.fractions.numpy(),[f for f,_ in expected],rtol=1e-4,atol=1e-4)
    np.testing.assert_allclose(batch.centroids.numpy(),[p for _,p in expected],rtol=1e-4,atol=.00025)
    if device.startswith('cuda'):
        with wp.ScopedCapture(device=device) as graph:
            batch.launch(state)
        wp.capture_launch(graph.graph)
        wp.synchronize_device(device)
        np.testing.assert_allclose(batch.fractions.numpy(),[f for f,_ in expected],rtol=1e-4,atol=1e-4)
        np.testing.assert_allclose(batch.centroids.numpy(),[p for _,p in expected],rtol=1e-4,atol=.00025)
    assert ptr == (batch.centroids.ptr,batch.fractions.ptr)


@pytest.mark.parametrize('device',['cpu','cuda:0'])
def test_near_dry_cylinder_centroid_stays_inside_solid(device):
    if device.startswith('cuda') and not wp.is_cuda_available():
        pytest.skip('CUDA unavailable')
    hull=DisplacementHull([Solid('cylinder',np.zeros(3),Rotation.from_euler('y',np.pi/2).as_matrix(),np.array([.041,.122]))])
    pose=np.array([[0.,0.,np.float32(.041-1.e-8),0.,0.,0.,1.]],dtype=np.float32)
    state=SimpleNamespace(body_q=wp.array(pose,dtype=wp.transform,device=device))
    batch=WarpDisplacement(hull,np.array([0],np.int32),0.,device)
    batch.launch(state)
    wp.synchronize_device(device)
    f=float(batch.fractions.numpy()[0])
    z=float(batch.centroids.numpy()[0,2])
    assert 0. < f < 1.e-9
    assert float(pose[0,2])-.041-1.e-8 <= z <= 1.e-8


def test_parallel_cad_clipping_tracks_mixed_depths_and_reordered_bodies():
    if not wp.is_cuda_available():
        pytest.skip('CUDA unavailable')
    from sim.physics.blue_displacement import blue_displacement

    model = mj.MjModel.from_xml_path(str(ROOT / 'uuv_mujoco/scenes/bluerov2_research_pool_scene.xml'))
    hull = blue_displacement(model, mj)
    reference = DisplacementHull(hull.solids)
    samples = poses()
    ids = np.arange(len(samples) - 1, -1, -2, dtype=np.int32)
    batch = WarpDisplacement(hull, ids, 0., 'cuda:0')
    assert batch.parts.shape == (len(ids), len(hull.solids))
    state = SimpleNamespace(body_q=wp.array(samples, dtype=wp.transform, device='cuda:0'))
    for rows in (samples, samples[::-1].copy()):
        state.body_q.assign(rows)
        batch.launch(state)
        expected = [reference.submerged(r[:3].astype(float), Rotation.from_quat(r[3:]).as_matrix(), 0.)
                    for r in rows[ids]]
        np.testing.assert_allclose(batch.fractions.numpy(), [f for f, _ in expected], atol=2e-6)
        np.testing.assert_allclose(batch.centroids.numpy(), [c for _, c in expected], atol=2e-6)
