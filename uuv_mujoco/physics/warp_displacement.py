"""Device-resident sealed primitive displacement for a flat water plane.

One immutable compound hull is shared by all worlds. Kernels evaluate in
float64 and expose float32 world-space results for Newton consumers.
"""
import math
import numpy as np
import warp as wp

from .displacement import DisplacementHull


@wp.func
def _box(size: wp.vec3d, normal: wp.vec3d, depth: wp.float64):
    widths = wp.float64(2.) * wp.cw_mul(size, wp.abs(normal))
    largest = wp.max(widths[0], wp.max(widths[1], widths[2]))
    active = wp.vec3i(int(widths[0] > largest*wp.float64(1e-6)),
                      int(widths[1] > largest*wp.float64(1e-6)),
                      int(widths[2] > largest*wp.float64(1e-6)))
    n = active[0] + active[1] + active[2]
    height = (widths[0]*wp.float64(active[0]) + widths[1]*wp.float64(active[1]) +
              widths[2]*wp.float64(active[2])) / wp.float64(2.) - wp.abs(depth)
    total = wp.float64(0.)
    first = wp.vec3d(0.)
    denom = wp.float64(1.)
    for k in range(3):
        if active[k] != 0:
            denom *= widths[k]
    if n == 2:
        denom *= wp.float64(2.)
    if n == 3:
        denom *= wp.float64(6.)
    for bits in range(8):
        ix = bits & 1
        iy = (bits >> 1) & 1
        iz = (bits >> 2) & 1
        if (ix == 0 or active[0] != 0) and (iy == 0 or active[1] != 0) and (iz == 0 or active[2] != 0):
            shift = wp.vec3d(widths[0]*wp.float64(ix), widths[1]*wp.float64(iy), widths[2]*wp.float64(iz))
            h = wp.max(wp.float64(0.), height-shift[0]-shift[1]-shift[2])
            term = h
            if n >= 2:
                term *= h
            if n == 3:
                term *= h
            if (ix+iy+iz) % 2 != 0:
                term = -term
            total += term
            first += term * (shift + wp.vec3d(h/wp.float64(n+1)))
    small = wp.clamp(total/denom, wp.float64(0.), wp.float64(.5))
    fraction = small
    if depth > wp.float64(0.):
        fraction = wp.float64(1.) - small
    offset = wp.vec3d(0.)
    if fraction > wp.float64(0.):
        for k in range(3):
            if active[k] != 0:
                offset[k] = (first[k]/widths[k]-total/wp.float64(2.))*wp.float64(2.)*size[k]*wp.sign(normal[k])/(denom*fraction)
    return wp.vec4d(fraction,offset[0],offset[1],offset[2])


@wp.func
def _cylinder(radius: wp.float64, length: wp.float64, normal: wp.vec3d, depth: wp.float64,
              nodes: wp.array(dtype=wp.float64), weights: wp.array(dtype=wp.float64)):
    radial = wp.sqrt(normal[0]*normal[0]+normal[1]*normal[1])
    axial = wp.abs(normal[2])
    sign = wp.sign(normal[2])
    pi = wp.float64(3.14159265358979323846)
    if radial < wp.float64(1.e-10):
        cut = wp.clamp(depth,-length,length)
        return wp.vec4d((cut+length)/(wp.float64(2.)*length),wp.float64(0.),wp.float64(0.),sign*(cut-length)/wp.float64(2.))
    lo = -length
    hi = length
    if axial > wp.float64(1.e-10):
        lo = wp.clamp((depth-radius*radial)/axial,-length,length)
        hi = wp.clamp((depth+radius*radial)/axial,-length,length)
    full = pi*radius*radius*(lo+length)
    volume = full
    radial_moment = wp.float64(0.)
    axial_moment = full*(lo-length)/wp.float64(2.)
    for j in range(24):
        z = (hi+lo)/wp.float64(2.)+(hi-lo)/wp.float64(2.)*nodes[j]
        weight = weights[j]*(hi-lo)/wp.float64(2.)
        cut = wp.clamp((depth-axial*z)/radial,-radius,radius)
        chord = wp.sqrt(wp.max(wp.float64(0.),radius*radius-cut*cut))
        area = radius*radius*wp.acos(-cut/radius)+cut*chord
        # Avoid cancellation in the thin circular segment near first contact.
        h = cut + radius
        if h < radius*wp.float64(1.e-4):
            ratio = h/radius
            area = (wp.float64(4.)/wp.float64(3.)*wp.sqrt(wp.float64(2.)*radius)*h*wp.sqrt(h)*
                    (wp.float64(1.)-wp.float64(3.)/wp.float64(20.)*ratio-
                     wp.float64(3.)/wp.float64(224.)*ratio*ratio))
        volume += weight*area
        radial_moment += weight*(-wp.float64(2.)/wp.float64(3.))*chord*chord*chord
        axial_moment += weight*z*area
    if volume <= wp.float64(0.):
        return wp.vec4d(0.)
    return wp.vec4d(wp.min(wp.float64(1.),volume/(wp.float64(2.)*length*pi*radius*radius)),
                    normal[0]/radial*radial_moment/volume,normal[1]/radial*radial_moment/volume,
                    sign*axial_moment/volume)


@wp.func
def _piece(j: int, up: wp.vec3d, depth: wp.float64,
              kinds: wp.array(dtype=wp.int32), centers: wp.array(dtype=wp.vec3d),
              rotations: wp.array(dtype=wp.mat33d), sizes: wp.array(dtype=wp.vec3d),
              volumes: wp.array(dtype=wp.float64), nodes: wp.array(dtype=wp.float64), weights: wp.array(dtype=wp.float64)):
    center = centers[j]
    local = wp.transpose(rotations[j])*up
    d = depth-wp.dot(up,center)
    size = sizes[j]
    extent = size[0]
    if kinds[j] == 0:
        extent = wp.dot(wp.abs(local),size)
    elif kinds[j] == 2:
        extent = size[0]*wp.sqrt(local[0]*local[0]+local[1]*local[1])+size[1]*wp.abs(local[2])
    f = wp.float64(0.)
    offset = wp.vec3d(0.)
    if d >= extent:
        f = wp.float64(1.)
    elif d > -extent:
        if kinds[j] == 0:
            result = _box(size, local, d)
        elif kinds[j] == 1:
            cut = d/size[0]
            fraction = (wp.float64(1.)+cut)*(wp.float64(1.)+cut)*(wp.float64(2.)-cut)/wp.float64(4.)
            off = -local*(wp.float64(3.)*(size[0]-d)*(size[0]-d)/(wp.float64(4.)*(wp.float64(2.)*size[0]-d)))
            result = wp.vec4d(fraction,off[0],off[1],off[2])
        else:
            result = _cylinder(size[0],size[1],local,d,nodes,weights)
        f = result[0]
        offset = wp.vec3d(result[1],result[2],result[3])
    volume = f*volumes[j]
    moment = volume*(center+rotations[j]*offset)
    return wp.vec4d(volume, moment[0], moment[1], moment[2])


@wp.func
def _clip(up: wp.vec3d, depth: wp.float64,
              kinds: wp.array(dtype=wp.int32), centers: wp.array(dtype=wp.vec3d),
              rotations: wp.array(dtype=wp.mat33d), sizes: wp.array(dtype=wp.vec3d),
              volumes: wp.array(dtype=wp.float64), nodes: wp.array(dtype=wp.float64), weights: wp.array(dtype=wp.float64)):
    clipped = wp.vec4d(0.)
    for j in range(kinds.shape[0]):
        clipped += _piece(j, up, depth, kinds, centers, rotations, sizes, volumes, nodes, weights)
    return clipped


@wp.kernel
def _plane(plane: wp.array(dtype=wp.float64),
              kinds: wp.array(dtype=wp.int32), centers: wp.array(dtype=wp.vec3d),
              rotations: wp.array(dtype=wp.mat33d), sizes: wp.array(dtype=wp.vec3d),
              volumes: wp.array(dtype=wp.float64), nodes: wp.array(dtype=wp.float64), weights: wp.array(dtype=wp.float64),
              output: wp.array(dtype=wp.vec4d)):
    up = wp.vec3d(plane[0], plane[1], plane[2])
    output[0] = _clip(up, plane[3], kinds, centers, rotations, sizes, volumes, nodes, weights)


@wp.kernel
def _pieces(ids: wp.array(dtype=wp.int32), pose: wp.array(dtype=wp.transform),
              kinds: wp.array(dtype=wp.int32), centers: wp.array(dtype=wp.vec3d),
              rotations: wp.array(dtype=wp.mat33d), sizes: wp.array(dtype=wp.vec3d),
              volumes: wp.array(dtype=wp.float64), nodes: wp.array(dtype=wp.float64), weights: wp.array(dtype=wp.float64),
              radius: wp.float64, surface: wp.float64, parts: wp.array2d(dtype=wp.vec4d)):
    i, j = wp.tid()
    transform = pose[ids[i]]
    depth = surface - wp.float64(wp.transform_get_translation(transform)[2])
    if wp.abs(depth) >= radius:
        return
    rotation = wp.quat_to_matrix(wp.normalize(wp.quatd(wp.transform_get_rotation(transform))))
    up = wp.transpose(rotation)*wp.vec3d(0.,0.,1.)
    parts[i, j] = _piece(j, up, depth, kinds, centers, rotations, sizes, volumes, nodes, weights)


@wp.kernel
def _evaluate(ids: wp.array(dtype=wp.int32), pose: wp.array(dtype=wp.transform),
              kinds: wp.array(dtype=wp.int32), centers: wp.array(dtype=wp.vec3d),
              rotations: wp.array(dtype=wp.mat33d), sizes: wp.array(dtype=wp.vec3d),
              volumes: wp.array(dtype=wp.float64), nodes: wp.array(dtype=wp.float64), weights: wp.array(dtype=wp.float64),
              total_volume: wp.float64, whole_center: wp.vec3d, radius: wp.float64, surface: wp.float64,
              parts: wp.array2d(dtype=wp.vec4d),
              fractions: wp.array(dtype=wp.float32), centroids: wp.array(dtype=wp.vec3)):
    i = wp.tid()
    transform = pose[ids[i]]
    origin = wp.vec3d(wp.transform_get_translation(transform))
    rotation = wp.quat_to_matrix(wp.normalize(wp.quatd(wp.transform_get_rotation(transform))))
    depth = surface-origin[2]
    if wp.abs(depth) >= radius:
        fractions[i] = wp.float32(depth > wp.float64(0.))
        centroids[i] = wp.vec3(origin+rotation*whole_center)
        return
    clipped = wp.vec4d(0.)
    if parts.shape[0] > 0:
        # Sum in the same order as the CPU even when clipping runs in parallel.
        for j in range(kinds.shape[0]):
            clipped += parts[i, j]
    else:
        up = wp.transpose(rotation)*wp.vec3d(0.,0.,1.)
        clipped = _clip(up, depth, kinds, centers, rotations, sizes, volumes, nodes, weights)
    immersed = clipped[0]
    moment = wp.vec3d(clipped[1], clipped[2], clipped[3])
    point = whole_center
    if immersed > wp.float64(0.):
        point = moment/immersed
    fractions[i] = wp.float32(immersed/total_volume)
    centroids[i] = wp.vec3(origin+rotation*point)


class WarpDisplacement:
    """Evaluate the CPU sealed hull for each Newton body without host transfers."""

    def __init__(self, hull, hull_ids, surface_z, device):
        ids = np.asarray(hull_ids)
        if ids.ndim != 1 or not len(ids) or ids.dtype.kind not in 'iu' or np.any(ids < 0):
            raise ValueError('expected nonnegative integer body IDs')
        if not math.isfinite(surface_z):
            raise ValueError('surface height must be finite')
        if not hull.solids:
            raise ValueError('expected sealed primitive geometry')
        self.device = wp.get_device(device)
        self.ids = wp.array(ids, dtype=wp.int32, device=self.device)
        self.fractions = wp.empty(len(ids),dtype=wp.float32,device=self.device)
        self.centroids = wp.empty(len(ids),dtype=wp.vec3,device=self.device)
        self.kinds = wp.array([{'box': 0, 'sphere': 1, 'cylinder': 2}[s.shape] for s in hull.solids],dtype=wp.int32,device=self.device)
        self.centers = wp.array(np.array([s.center for s in hull.solids]),dtype=wp.vec3d,device=self.device)
        self.rotations = wp.array(np.array([s.rotation for s in hull.solids]),dtype=wp.mat33d,device=self.device)
        self.sizes = wp.array(np.array([np.pad(s.size,(0,3-len(s.size))) for s in hull.solids]),dtype=wp.vec3d,device=self.device)
        self.volumes = wp.array(np.array([s.volume for s in hull.solids]),dtype=wp.float64,device=self.device)
        nodes, weights = np.polynomial.legendre.leggauss(24)
        self.nodes = wp.array(nodes,dtype=wp.float64,device=self.device)
        self.weights = wp.array(weights,dtype=wp.float64,device=self.device)
        self.total_volume = hull.volume
        self.center = wp.vec3d(*hull.center)
        self.radius = hull.radius
        self.surface = surface_z
        # Only large CUDA hulls benefit from spreading the FP64 cuts across lanes.
        rows = len(ids) if self.device.is_cuda and len(hull.solids) >= 32 else 0
        self.parts = wp.empty((rows, len(hull.solids)), dtype=wp.vec4d, device=self.device)

    def launch(self, state):
        """Launch in the current stream using preallocated buffers."""
        inputs = [self.ids, state.body_q, self.kinds, self.centers, self.rotations,
                  self.sizes, self.volumes, self.nodes, self.weights]
        if self.parts.shape[0]:
            wp.launch(_pieces, dim=self.parts.shape, device=self.device,
                      inputs=[*inputs, self.radius, self.surface, self.parts])
        wp.launch(_evaluate, dim=len(self.ids), device=self.device,
                  inputs=[*inputs, self.total_volume, self.center, self.radius, self.surface,
                          self.parts, self.fractions, self.centroids])


class CompiledDisplacement(DisplacementHull):
    """Evaluate a single CPU waterline [m] with the same FP64 clip as the GPU."""

    def __init__(self, solids):
        super().__init__(solids)
        buffers = WarpDisplacement(self, [0], 0., 'cpu')
        plane = wp.empty(4, dtype=wp.float64, device='cpu')
        result = wp.empty(1, dtype=wp.vec4d, device='cpu')
        self._plane = plane.numpy()
        self._result = result.numpy()[0]
        # Keep the arrays alive for the recorded command, one set per runtime.
        self._arrays = [plane, buffers.kinds, buffers.centers, buffers.rotations,
                        buffers.sizes, buffers.volumes, buffers.nodes, buffers.weights, result]
        self.prepared = wp.launch(_plane, dim=1, inputs=self._arrays, device='cpu', record_cmd=True)

    def submerged(self, origin, rotation, surface_z):
        """Return immersed volume fraction and world centroid [m]."""
        depth = surface_z - origin[2]
        if abs(depth) >= self.radius:
            return float(depth > 0.), origin + rotation @ self.center
        self._plane[:3] = rotation[2]
        self._plane[3] = depth
        self.prepared.launch()
        volume = self._result[0]
        center = self._result[1:] / volume if volume > 0. else self.center
        return float(volume / self.volume), origin + rotation @ center
