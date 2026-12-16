"""Apply the common underwater model to Gazebo's own state each iteration."""
from pathlib import Path
import resource
import sys
from tempfile import TemporaryDirectory
import time

_entry = time.monotonic_ns()

from gz.sim8 import TestFixture, World, Model, Link, world_entity
from gz.math7 import Vector3d
import feedback_timing as trace
from feedback_common import read, wrench


src, dst = map(Path, sys.argv[1:])
values = read(src)
n, dt, mass = values['n'], values['dt'], values['mass']
ix, iy, iz = values['inertia']
sdf = f"""<sdf version="1.10">
<world name="probe">
  <gravity>0 0 0</gravity>
  <physics name="fixed" type="ignored">
    <max_step_size>{dt}</max_step_size><real_time_factor>0</real_time_factor>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <model name="proxy">
    <static>false</static>
    <link name="body">
      <inertial>
        <mass>{mass}</mass>
        <inertia>
          <ixx>{ix}</ixx><iyy>{iy}</iyy><izz>{iz}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
    </link>
  </model>
</world>
</sdf>"""
states = []
link = None
k = 0
previous = None


def pre(info, ecm):
    global link, k
    if info.paused:
        return
    if link is None:
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "proxy"))
        link = Link(model.link_by_name(ecm, "body"))
        link.enable_velocity_checks(ecm, True)
    if previous is None:
        q, v, w = (0.,0.,0.,1.), (0.,0.,0.), (0.,0.,0.)
    else:
        q, v, w = previous[4:8], previous[8:11], previous[11:14]
    force, torque = wrench(q, v, w, values['motors'][k], values['current'], values['linear'],
                            values['quadratic'], values['lever'], values['lift'], values['weight'])
    link.add_world_wrench(ecm, Vector3d(*force), Vector3d(*torque))
    k += 1


def xyz(v):
    return v.x(), v.y(), v.z()


def post(info, ecm):
    global previous
    if info.paused:
        return
    pose = link.world_pose(ecm)
    q = pose.rot()
    previous = (info.sim_time.total_seconds(), *xyz(pose.pos()), *xyz(q), q.w(),
                *xyz(link.world_linear_velocity(ecm)), *xyz(link.world_angular_velocity(ecm)))
    states.append(previous)
    trace.mark(samples)


with TemporaryDirectory() as d:
    path = Path(d)/"proxy.sdf"
    path.write_text(sdf)
    fixture = TestFixture(str(path))
    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    samples = trace.begin()
    trace.mark(samples)
    start = time.perf_counter()
    cpu_start = time.process_time()
    fixture.server().run(True, n, False)
    elapsed = time.perf_counter()-start
    cpu_s = time.process_time() - cpu_start
    trace.finish(samples, dst, _entry)
    print("Gazebo in-container process, loop CPU percent", 100. * cpu_s / elapsed,
          "high-water RSS MiB", resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024)
    print("Gazebo", k, "steps in", elapsed, "s")
if k != n or len(states) != n:
    raise RuntimeError("missing simulation steps")
with dst.open("x") as f:
    for row in states:
        print(*row, file=f)
