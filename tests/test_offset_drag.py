import numpy as np
import pytest
from sim.physics.offset_drag import shifted_resistance


@pytest.mark.parametrize("axis,rotation,direction", [(0,1,2),(2,1,0),(0,2,1),(1,2,0)])
def test_lever_kinematics_and_energy(axis, rotation, direction):
    basis = np.eye(3)
    for h in (-.12, 0., .12):
        position = h*basis[direction]
        arm = np.cross(position, basis[axis])[rotation]
        for x, omega in [(-.2, 1.), (0., -1.), (.5, 0.), (.03, 4.)]:
            point = x*basis[axis] + np.cross(omega*basis[rotation], position)
            f, m = shifted_resistance(x, omega, 12., arm)
            f -= 12.*x
            assert f == pytest.approx(-12.*point[axis])
            assert m == pytest.approx(np.cross(position, f*basis[axis])[rotation])
            assert f*x + m*omega == pytest.approx(-12.*point[axis]**2)


def test_invalid_lever():
    for args in [(1., 1., -1., 0.), (1., 1., 3., .16), (float('nan'), 0., 1., .1)]:
        with pytest.raises(ValueError):
            shifted_resistance(*args)
