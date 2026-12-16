"""Render the active MJCF's mesh bodies in a separate Viser scene."""

from collections import deque
import os

import mujoco as mj
import numpy as np


def compact_mesh(vertices, faces):
    """Cluster one visual mesh in 2 mm cells, preserving separate parts and colors."""
    keys = np.rint(vertices / .002).astype(np.int32)
    _, indices, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    indices = indices.reshape(-1)
    centers = np.column_stack([np.bincount(indices, weights=axis) / counts for axis in vertices.T])
    triangles = indices[faces]
    i, j, k = triangles.T
    triangles = triangles[(i != j) & (i != k) & (j != k)]
    if not len(triangles):
        return vertices, faces
    # Front and back faces use the same double-sided material.
    _, first = np.unique(np.sort(triangles, axis=1), axis=0, return_index=True)
    return centers.astype(vertices.dtype), triangles[np.sort(first)].astype(faces.dtype)


class PoolScene:
    """Render body transforms without publishing pose on the measurement bus."""

    def __init__(self, server, scene):
        self.server = server
        self.model = m = mj.MjModel.from_xml_path(str(scene))
        self.data = mj.MjData(m)
        mj.mj_kinematics(m, self.data)
        self.base = m.body("base_link").id
        self.center = self.data.xpos[self.base].copy()
        self.anchor = self.center.copy()
        self.path = deque(maxlen=250)
        self.handles = {}
        s = server.scene
        s.set_up_direction("+z")
        self.world = s.add_frame("/World", show_axes=False)
        gradient = np.linspace([17, 76, 96], [4, 21, 38], 256).astype(np.uint8)
        s.set_background_image(np.repeat(gradient[:, None, :], 32, axis=1), format="png")
        s.configure_environment_map("studio", environment_intensity=1.15)
        s.add_light_directional("/Lights/Key", position=(1, -2, 4), intensity=1.65)
        compact = os.environ.get("UUV_VISER_COMPACT") == "1"
        original = displayed = 0
        for i in range(m.ngeom):
            g = m.geom(i)
            body = int(g.bodyid[0])
            if not body or int(g.type[0]) != mj.mjtGeom.mjGEOM_MESH:
                continue
            idx = int(g.dataid[0])
            material = int(g.matid[0])
            rgba = m.mat_rgba[material] if material >= 0 else g.rgba
            if rgba[3] <= 0:
                continue
            parent = "/World/Vehicle/" + m.body(body).name
            if body not in self.handles:
                self.handles[body] = s.add_frame(parent, show_axes=False,
                    position=self.data.xpos[body].copy(), wxyz=self.data.xquat[body].copy())
            v, f = m.mesh_vertadr[idx], m.mesh_faceadr[idx]
            vertices = m.mesh_vert[v:v+m.mesh_vertnum[idx]].copy()
            faces = m.mesh_face[f:f+m.mesh_facenum[idx]].copy()
            original += len(faces)
            if compact:
                vertices, faces = compact_mesh(vertices, faces)
            displayed += len(faces)
            s.add_mesh_simple(parent+f"/mesh-{i}", vertices, faces, color=tuple((rgba[:3]*255).astype(int).tolist()),
                position=g.pos.copy(), wxyz=g.quat.copy(), side="double")
        if compact:
            print(f"[viser] Compact visual mesh: {displayed} of {original} triangles", flush=True)
        if not self.handles:
            raise RuntimeError("MJCF contains no visible vehicle meshes")
        floor = m.geom("pool_floor")
        x, y = floor.size[:2]
        # A plane's final size is a rendering scale. Box floors have a physical half-height.
        plane = int(floor.type[0]) == mj.mjtGeom.mjGEOM_PLANE
        low = float(floor.pos[2] + (0. if plane else floor.size[2]))
        height = -low
        self.pool_center = np.array([0., 0., low/2])
        grid = dict(cell_size=.25, section_size=1., cell_color=(29, 87, 108),
                    section_color=(54, 127, 147), cell_thickness=.55, section_thickness=1.,
                    plane_color=(9, 44, 65), fade_distance=14.)
        s.add_grid("/World/Pool/Floor", width=2*x, height=2*y, position=(0,0,low), plane_opacity=.78, **grid)
        for sign in (-1,1):
            s.add_grid(f"/World/Pool/Y{sign}", plane="xz", width=2*x, height=height,
                       position=(0,sign*y,low/2), **grid)
            s.add_grid(f"/World/Pool/X{sign}", plane="yz", width=2*y, height=height,
                       position=(sign*x,0,low/2), **grid)
        rims = []
        for z in (low, 0.):
            corners = [(-x,-y,z),(x,-y,z),(x,y,z),(-x,y,z)]
            rims.extend(zip(corners,corners[1:]+corners[:1]))
        for a in (-x,x):
            for b in (-y,y):
                rims.append(((a,b,low),(a,b,0.)))
                for z in np.arange(low,0,.25):
                    d = .22 if abs(z-round(z)) < 1e-4 else .09
                    rims.append(((a,b,z),(a-np.sign(a)*d,b,z)))
        s.add_line_segments("/World/Pool/Edges", np.array(rims), colors=(115,199,204),
                            thickness=1.3, thickness_units="screen")
        self.track = None
        self.follow = True
        self.last_time = -1.
        self.camera_mode = "Orbit"
        server.on_client_connect(self.focus)

    def focus(self, client):
        """Center a connected browser on the selected viewpoint."""
        offsets = {"Orbit": (.86,-.95,.44), "Side": (0.,-1.28,.06), "Pool": (4.,-7.,5.5)}
        target = self.anchor if self.camera_mode != "Pool" else self.pool_center
        client.camera.up_direction = (0.,0.,1.)
        client.camera.position = target + offsets[self.camera_mode]
        client.camera.look_at = target.copy()
        client.camera.fov = .74 if self.camera_mode == "Pool" else .50
        client.camera.near = .008

    def view(self, mode):
        """Select the shared viewpoint and camera tracking mode."""
        self.camera_mode = mode
        self.follow = mode != "Pool"
        self.world.position = self.anchor - self.center if self.follow else np.zeros(3)
        for client in self.server.get_clients().values():
            self.focus(client)

    def draw(self, frame):
        """Apply the latest private render frame without advancing physics."""
        if frame is None or self.last_time == frame[0]:
            return
        self.last_time = frame[0]
        m, d = self.model, self.data
        if len(frame) != 2 + m.nq + m.nu:
            raise RuntimeError("Physics and renderer dimensions do not match")
        d.qpos[:] = frame[2:2+m.nq]
        mj.mj_kinematics(m, d)
        point = d.xpos[self.base].copy()
        with self.server.atomic():
            for i, handle in self.handles.items():
                handle.position = d.xpos[i].copy()
                handle.wxyz = d.xquat[i].copy()
            # Do not integrate browser camera updates. Delayed acknowledgements
            # cause drift over SSH. Move the world relative to one fixed orbit.
            if self.follow:
                self.world.position = self.anchor - point
            self.center = point
            if not self.path or np.linalg.norm(point - self.path[-1]) >= .025:
                self.path.append(point)
                if len(self.path) >= 2:
                    points = np.asarray(self.path)
                    segments = np.stack((points[:-1], points[1:]), axis=1)
                    if self.track is None:
                        self.track = self.server.scene.add_line_segments("/World/Pool/Track", segments,
                            colors=(253,190,93), thickness=2., thickness_units="screen")
                    else:
                        self.track.points = segments
