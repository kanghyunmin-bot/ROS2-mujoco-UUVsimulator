"""Body twist and sampled-data release contract."""
from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from uuv_mujoco.sim.runtime.measured_release import measured_release

def streams():
    t = np.arange(0., 1.01, .01)
    pose = np.column_stack((t, t, 2*t, 3+t))
    velocity = np.column_stack((t, np.broadcast_to([1.,2.,1.], (len(t),3))))
    attitude = np.column_stack((t, np.broadcast_to([0.,0.,np.pi/2,0.,0.,1.], (len(t),6))))
    return pose, velocity, attitude

def test_frame_and_lever():
    p,v,a = streams()
    s = measured_release(.5, p, v, a, marker_body=[.1,0,0])
    np.testing.assert_allclose(s.xy, [.5,.9], atol=1e-10)
    np.testing.assert_allclose(s.velocity_body, [2,-1.1,1], atol=1e-10)
    np.testing.assert_allclose(s.omega_body, [0,0,1])
    args=SimpleNamespace()
    s.configure(args)
    np.testing.assert_allclose(Rotation.from_euler('xyz',args.initial_rpy_rad).apply(
        args.release_linear_velocity_body),[1.1,2,1],atol=1e-10)

def test_release_never_uses_later_data():
    p,v,a=streams()
    expected=measured_release(.506,p,v,a)
    for x in [p,v,a]:
        x[x[:,0]>.506,1:]=np.nan
    actual=measured_release(.506,p,v,a)
    np.testing.assert_allclose(actual.xy,expected.xy)
    np.testing.assert_allclose(actual.rpy,[0,0,np.pi/2+.006])
    np.testing.assert_allclose(actual.velocity_body,expected.velocity_body)
    with pytest.raises(ValueError):
        measured_release(.506,p,v[:20],a)
    with pytest.raises(ValueError):
        measured_release(.506,p,v,a[::-1])
    v[50,1]=np.nan
    with pytest.raises(ValueError):
        measured_release(.506,p,v,a)

def test_detect_reset_and_pressure_error():
    s = measured_release(.5,*streams())
    rot = Rotation.from_euler("xyz",s.rpy)
    q = np.r_[s.xy,-1.,rot.as_quat()[[3,0,1,2]]]
    u = np.r_[rot.apply(s.velocity_body),s.omega_body]
    assert max(s.check_free_joint(q,u,1.,1.)) < 1e-9
    for bad,depth in [(np.zeros(6),1.),(u,1.01)]:
        with pytest.raises(ValueError):
            s.check_free_joint(q,bad,depth,1.)
