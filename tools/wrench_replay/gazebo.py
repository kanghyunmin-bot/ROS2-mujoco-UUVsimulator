"""Replay one fixed SI world wrench per Gazebo Sim 8 physics iteration."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time

from gz.sim8 import TestFixture, World, Model, Link, world_entity
from gz.math7 import Vector3d


src, dst = map(Path, sys.argv[1:])
with src.open() as f:
    n, dt, mass, ix, iy, iz = f.readline().split()
    loads = [list(map(float, s.split())) for s in f]
n, dt = int(n), float(dt)
assert len(loads) == n and all(len(row) == 6 for row in loads)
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


def pre(info, ecm):
    global link, k
    if info.paused:
        return
    if link is None:
        model = Model(World(world_entity(ecm)).model_by_name(ecm, "proxy"))
        link = Link(model.link_by_name(ecm, "body"))
        link.enable_velocity_checks(ecm, True)
    f = loads[k]
    link.add_world_wrench(ecm, Vector3d(*f[:3]), Vector3d(*f[3:]))
    k += 1


def xyz(v):
    return v.x(), v.y(), v.z()


def post(info, ecm):
    if info.paused:
        return
    pose = link.world_pose(ecm)
    q = pose.rot()
    states.append((info.sim_time.total_seconds(), *xyz(pose.pos()), *xyz(q), q.w(),
                   *xyz(link.world_linear_velocity(ecm)), *xyz(link.world_angular_velocity(ecm))))


with TemporaryDirectory() as d:
    path = Path(d)/"proxy.sdf"
    path.write_text(sdf)
    fixture = TestFixture(str(path))
    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    start = time.perf_counter()
    fixture.server().run(True, n, False)
    elapsed = time.perf_counter()-start
    print("Gazebo", k, "steps in", elapsed, "s")
if k != n or len(states) != n:
    raise RuntimeError("missing simulation steps")
with dst.open("x") as f:
    for row in states:
        print(*row, file=f)
