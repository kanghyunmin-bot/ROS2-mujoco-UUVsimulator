"""BlueROV2 Standard sealed envelopes, registered in the base_link FLU frame.

Visual materials are open surfaces. They constrain the exterior of the two
pressure vessels and the four float covers. The actual sealed fraction of
each assembly is unknown. The runtime retains the configured full-submersion
volume and trim. Frame voids and propeller bores are never filled.
"""
from __future__ import annotations

import numpy as np

from physics.displacement import Solid
from physics.warp_displacement import CompiledDisplacement


def _surface(model, mj, number):
    name = f"bluerov2_body_material_{number:02d}"
    geom = model.geom(name)
    if geom.bodyid[0] != model.body("base_link").id or geom.type[0] != mj.mjtGeom.mjGEOM_MESH:
        raise ValueError(f"Expected the registered BlueROV2 mesh {name}")
    i = int(geom.dataid[0])
    a, b = model.mesh_vertadr[i], model.mesh_faceadr[i]
    rotation = np.empty(9)
    mj.mju_quat2Mat(rotation, geom.quat)
    vertices = model.mesh_vert[a:a + model.mesh_vertnum[i]] @ rotation.reshape(3, 3).T + geom.pos
    return vertices, model.mesh_face[b:b + model.mesh_facenum[i]]


def _cover_grid(model, mj):
    # Blue covers have a flat lip. Sample their upper skin from above, then
    # reduce columns to rectangular strips of the same volume. All dimensions in m.
    vertices, faces = _surface(model, mj, 15)
    lip = vertices[:, 2].min()
    if not .060 < lip < .063 or not .133 < vertices[:, 2].max() < .139:
        raise ValueError("Unexpected BlueROV2 float-cover registration")
    step = .002
    xs = np.arange(-.219, .220, step)
    ys = np.arange(.061, .160, step)
    z = np.full((len(xs), len(ys)), lip)
    # Fold the two nearly symmetric sides. Mirroring avoids a spurious roll
    # moment from tessellation noise. No triangle spans the centerline.
    vertices[:, 1] = np.abs(vertices[:, 1])
    triangles = vertices[faces]
    lo, hi = triangles.min(1), triangles.max(1)
    x0, x1 = np.searchsorted(xs, [lo[:, 0], hi[:, 0]])
    y0, y1 = np.searchsorted(ys, [lo[:, 1], hi[:, 1]])
    for i in np.flatnonzero((x1 > x0) & (y1 > y0)):
        a, b, c = triangles[i]
        u, v = b - a, c - a
        determinant = u[0] * v[1] - u[1] * v[0]
        if abs(determinant) < 1.e-14:
            continue
        ix, iy = slice(x0[i], x1[i]), slice(y0[i], y1[i])
        x, y = xs[ix, None] - a[0], ys[None, iy] - a[1]
        s = (x * v[1] - y * v[0]) / determinant
        t = (y * u[0] - x * u[1]) / determinant
        hit = (s >= 0) & (t >= 0) & (s + t <= 1)
        height = a[2] + u[2] * s + v[2] * t
        np.maximum(z[ix, iy], height, where=hit, out=z[ix, iy])

    return xs, ys, z - lip, lip, step


def _covers(model, mj, *, strips=6, bands=2):
    xs, ys, z, lip, step = _cover_grid(model, mj)
    # Leave an open channel across both vertical shrouds, including a small
    # margin for the asymmetric fore/aft position of the two T200 sites.
    well_x = model.site("thr_ver_lf").pos[0]
    for sign in (-1., 1.):
        columns = np.flatnonzero((xs - well_x) * sign >= .050 + step / 2)
        for strip in np.array_split(columns, strips):
            for band in np.array_split(np.arange(len(ys)), bands):
                thickness = z[np.ix_(strip, band)]
                if thickness.max() <= 0.:
                    continue
                active = band[np.any(thickness > 0., axis=0)]
                width = active[-1] - active[0] + 1
                height = thickness.sum() / (len(strip) * width)
                size = .5 * np.array([len(strip) * step, width * step, height])
                y = (ys[active[0]] + ys[active[-1]]) / 2.
                for side in (-1., 1.):
                    center = np.array([xs[strip].mean(), side * y, lip + size[2]])
                    yield Solid("box", center, np.eye(3), size)


def _vessels(model, mj):
    skin, _ = _surface(model, mj, 1)
    axis = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])

    def section(start, end, z, radius):
        center = np.array([.5 * (start + end), 0., z])
        return Solid("cylinder", center, axis, np.array([radius, .5 * (end - start)]))

    # Material 01 has pairs of concentric rings at the tube ends. The
    # registered ring stations and cap lengths are fixed for this CAD revision.
    for rear, front, z, cap in ((-.1492, .1492, .0725, .012), (-.1084, .1138, -.0396, .012)):
        mask = (abs(skin[:, 0] - rear) < .0003) | (abs(skin[:, 0] - front) < .0003)
        radii = np.hypot(skin[mask, 1], skin[mask, 2] - z)
        if len(radii) < 100 or not .040 < np.percentile(radii, 75) < .060:
            raise ValueError("Unexpected BlueROV2 tube end rings")
        radius = float(np.percentile(radii, 75))
        yield section(rear - cap, rear, z, radius)
        yield section(rear, front, z, radius)
        yield section(front, front + cap, z, radius)

    # A stepped circular nose follows the outer dome instead of extending
    # the full tube radius into the camera's field of view.
    dome = skin[(skin[:, 0] >= .1612) & (np.abs(skin[:, 1]) < .055) & (skin[:, 2] > .02)]
    if len(dome) < 100 or not .209 < dome[:, 0].max() < .214:
        raise ValueError("Unexpected BlueROV2 camera dome")
    edges = np.linspace(.1612, dome[:, 0].max(), 9)
    for a, b in zip(edges[:-1], edges[1:]):
        band = dome[(dome[:, 0] >= a) & (dome[:, 0] <= b)]
        if not len(band):
            raise ValueError("Missing BlueROV2 dome section")
        yield section(a, b, .0725, np.sqrt(np.mean(band[:, 1]**2 + (band[:, 2] - .0725)**2)))


def blue_displacement(model, mj, *, refined=False):
    """Build displacement primitives from registered visual meshes.

    Args:
        model: The registered MuJoCo model.
        mj: The MuJoCo module.
        refined: Increase the float-cover spatial resolution while retaining
            the same sampled visual surface and the open motor wells.

    Returns:
        An immutable displacement hull.
    """
    strips, bands = (12, 4) if refined else (6, 2)
    return CompiledDisplacement([*_vessels(model, mj), *_covers(model, mj, strips=strips, bands=bands)])
