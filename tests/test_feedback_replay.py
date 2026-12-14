"""The common load must depend on each engine's current state."""
import math

import numpy as np
import pytest

from tools.wrench_replay.feedback_common import read, rotate, wrench


def test_drag_opposes_relative_motion_and_buoyancy_has_com_moment():
    identity = (0.,0.,0.,1.)
    velocity, current, angular = (1.,-2.,.3), (.2,.1,0.), (.4,-.2,.1)
    linear = (1.,2.,3.,4.,5.,6.)
    quadratic = (2.,3.,4.,5.,6.,7.)
    force, torque = wrench(identity,velocity,angular,(0.,)*6,current,linear,quadratic,
                           (.2,0.,0.),10.,10.)
    relative = np.r_[np.array(velocity)-current,angular]
    dynamic = np.r_[force,torque] - [0.,0.,0.,0.,-2.,0.]
    assert np.dot(relative,dynamic) < 0.
    assert torque[1] == pytest.approx(-2. - (5.+6.*.2)*(-.2))
    stopped, _ = wrench(identity,current,(0.,)*3,(0.,)*6,current,linear,quadratic,(0.,)*3,10.,10.)
    assert stopped == pytest.approx((0.,0.,0.))


def test_rotated_motor_and_current_use_world_coordinates():
    q = (0.,0.,math.sqrt(.5),math.sqrt(.5))
    assert rotate(q,(1.,0.,0.)) == pytest.approx((0.,1.,0.),abs=1e-14)
    force, torque = wrench(q,(0.,1.,0.),(0.,)*3,(2.,0.,0.,0.,0.,1.),(0.,)*3,
                           (1.,)*6,(0.,)*6,(0.,)*3,0.,0.)
    assert force == pytest.approx((0.,1.,0.),abs=1e-14)
    assert torque == pytest.approx((0.,0.,1.),abs=1e-14)
    with pytest.raises(ValueError, match='quaternion'):
        rotate((0.,0.,0.,0.),(1.,0.,0.))


def test_load_file_rejects_missing_or_nonfinite_data(tmp_path):
    path = tmp_path/'loads.txt'
    path.write_text('1 .0005 10 1 1 1\n0 0 0\n1 1 1 1 1 1\n2 2 2 2 2 2\n0 0 .1 98 98\n1 2 3 4 5 6\n')
    assert read(path)['motors'] == [(1.,2.,3.,4.,5.,6.)]
    path.write_text(path.read_text().replace('1 2 3 4 5 6', 'nan 2 3 4 5 6'))
    with pytest.raises(ValueError, match='feedback inputs'):
        read(path)
