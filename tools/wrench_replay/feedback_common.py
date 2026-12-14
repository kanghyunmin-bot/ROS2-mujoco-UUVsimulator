"""Common submerged, body-diagonal feedback model in SI units.

Quaternion order is xyzw. Velocity and applied wrench are in world axes;
angular velocity and moments are referenced to the center of mass.
"""
import math


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def rotate(q, value):
    x, y, z, w = q
    norm = math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(norm) or abs(norm-1.) > 1.e-4:
        raise ValueError("invalid body quaternion")
    xyz = (x/norm, y/norm, z/norm)
    w /= norm
    t = tuple(2*x for x in cross(xyz, value))
    c = cross(xyz, t)
    return tuple(a+w*b+d for a,b,d in zip(value,t,c))


def wrench(q, velocity, angular, motor, current, linear, quadratic, lever, lift, weight):
    """Return world force and COM moment based on current engine state."""
    inv = (-q[0], -q[1], -q[2], q[3])
    relative = rotate(inv, tuple(v-c for v,c in zip(velocity,current))) + rotate(inv, angular)
    drag = tuple(-(a+b*abs(v))*v for a,b,v in zip(linear,quadratic,relative))
    force = rotate(q, tuple(d+m for d,m in zip(drag[:3],motor[:3])))
    torque = rotate(q, tuple(d+m for d,m in zip(drag[3:],motor[3:])))
    buoyancy = (0., 0., lift)
    hydro = cross(rotate(q, lever), buoyancy)
    return (force[0], force[1], force[2]+lift-weight), tuple(x+y for x,y in zip(torque, hydro))


def read(path):
    """Read an immutable force schedule and reject malformed or nonfinite rows."""
    with open(path) as f:
        header = f.readline().split()
        if len(header) != 6:
            raise ValueError("invalid header")
        n = int(header[0])
        dt, mass, ix, iy, iz = map(float, header[1:])
        current = tuple(map(float, f.readline().split()))
        linear = tuple(map(float, f.readline().split()))
        quadratic = tuple(map(float, f.readline().split()))
        hydro = tuple(map(float, f.readline().split()))
        motors = [tuple(map(float, line.split())) for line in f]
    if (n < 1 or len(current) != 3 or len(linear) != 6 or len(quadratic) != 6 or len(hydro) != 5
            or len(motors) != n or any(len(row) != 6 for row in motors)
            or not all(math.isfinite(x) for x in (dt,mass,ix,iy,iz,*current,*linear,*quadratic,*hydro,
                                                  *(v for row in motors for v in row)))
            or min(dt,mass,ix,iy,iz) <= 0 or min(*linear,*quadratic) < 0):
        raise ValueError("invalid feedback inputs")
    return dict(n=n, dt=dt, mass=mass, inertia=(ix,iy,iz), current=current, linear=linear,
                quadratic=quadratic, lever=hydro[:3], lift=hydro[3], weight=hydro[4], motors=motors)
