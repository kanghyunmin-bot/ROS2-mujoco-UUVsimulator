"""Build reproducible BlueROV2 bare-hull screening cases for OpenFOAM simpleFoam."""
from pathlib import Path
import argparse
import json
import hashlib
import numpy as np
from scipy import ndimage
import trimesh


def _regularize_solid(solid):
    """Fill ambiguous voxel corners/edges so the boundary is locally manifold."""
    offsets = list(np.ndindex(2, 2, 2))
    ambiguous = np.zeros(256, dtype=bool)
    for code in range(256):
        cube = np.array([(code >> bit) & 1 for bit in range(8)], dtype=bool).reshape(2,2,2)
        ambiguous[code] = ndimage.label(cube)[1] > 1 or ndimage.label(~cube)[1] > 1
    solid = solid.copy()
    for _ in range(100):
        codes = np.zeros(tuple(n-1 for n in solid.shape), dtype=np.uint8)
        for bit, offset in enumerate(offsets):
            slices = tuple(slice(k, k+n) for k,n in zip(offset, codes.shape))
            codes |= solid[slices].astype(np.uint8) << bit
        bad = ambiguous[codes]
        if not bad.any():
            return solid
        for offset in offsets:
            slices = tuple(slice(k, k+n) for k,n in zip(offset, codes.shape))
            solid[slices] |= bad
    raise ValueError("Voxel boundary regularization did not converge")


def _mesh(h, refinement=1, *, near_hull=False, historical=False):
    assets = Path(__file__).resolve().parents[1] / "uuv_mujoco/assets/bluerov2_standard"
    hull = trimesh.util.concatenate([trimesh.load_mesh(p, process=False)
                                     for p in sorted(assets.glob("body_material_*.obj"))])
    hull.apply_translation(-hull.bounds.mean(axis=0))
    # Sample CAD surfaces at subcell resolution before aggregating thin structures.
    vox = hull.voxelized(pitch=h/4).fill()
    core = np.ceil(hull.extents / (2*h)).astype(int) + 2
    growth = 1.21 ** np.arange(1, 16)
    extra = h * np.cumsum(growth if historical else np.minimum(growth, 6.0))
    xyz = [np.r_[-extra[::-1]-n*h, np.arange(-n, n+1)*h, extra+n*h] for n in core]
    counts = np.zeros(tuple(len(x)-1 for x in xyz), dtype=int)
    ijk = np.floor(vox.points/h).astype(int) + core + len(extra)
    np.add.at(counts, tuple(ijk.T), 1)
    solid = ndimage.binary_fill_holes(counts >= 10)
    # Close sub-grid slots and single-cell dead ends before generating wall patches.
    solid = ndimage.binary_closing(solid, structure=np.ones((3, 3, 3)))
    if not historical:
        solid = _regularize_solid(solid)
    labels, _ = ndimage.label(~solid)
    fluid = labels == labels[0, 0, 0]
    info = dict(h_m=h, extent_m=hull.extents.tolist(), cells=int(fluid.sum()),
                solid_volume_m3=float(np.sum(~fluid)*h**3),
                area_m2=[float(np.any(~fluid, axis=i).sum()*h*h) for i in range(3)])
    # Freeze the reference voxel boundary; refinement only subdivides its cells.
    identity = hashlib.sha256()
    for coordinate in xyz:
        identity.update(coordinate.astype("<f8").tobytes())
    identity.update(np.packbits(fluid).tobytes())
    info["geometry_sha256"] = identity.hexdigest()
    info["reference_pitch_m"] = h
    info["refinement"] = refinement
    info["geometry_note"] = "Closed voxel screening proxy; not watertight CAD validation."
    if not isinstance(refinement, int) or refinement < 1:
        raise ValueError("Refinement must be a positive integer")
    info["refinement_region"] = "inner coordinate bands" if near_hull else "entire domain"
    info["historical"] = historical
    if refinement > 1:
        for axis, x in enumerate(xyz):
            repeats = np.full(len(x) - 1, refinement)
            if near_hull:
                # Preserve both the outer boundary and every wall coordinate.
                # Limit cell aspect ratio to eight even where an outer
                # interval crosses a refined band on another axis.
                splits = np.ceil(np.diff(x) * refinement / (8 * h)).astype(int)
                repeats[:len(extra)] = splits[:len(extra)]
                repeats[-len(extra):] = splits[-len(extra):]
            xyz[axis] = np.concatenate([np.linspace(a, b, n, endpoint=False)
                                        for a, b, n in zip(x[:-1], x[1:], repeats)] + [x[-1:]])
            fluid = np.repeat(fluid, repeats, axis=axis)
    info["h_m"] = h / refinement
    info["cells"] = int(fluid.sum())
    print(info, flush=True)
    return xyz, fluid, info


def _write(p, cls, contents):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text("FoamFile\n{\nversion 2.0;\nformat ascii;\nclass " + cls +
                 ";\nobject " + p.name + ";\n}\n" + contents + "\n")


def _items(rows):
    return f"{len(rows)}\n(\n" + "\n".join(rows) + "\n)\n"


def _poly(root, xyz, fluid, axis, direction=1):
    dst = root/"constant/polyMesh"
    # i, j, k with right-handed cyclic faces. Internal faces sorted owner then neighbour.
    cells = np.argwhere(fluid)
    ids = np.full(fluid.shape, -1)
    ids[fluid] = np.arange(len(cells))
    pads = np.pad(ids, 1, constant_values=-2)
    patches = {key: [] for key in ("inlet", "outlet", "far", "hull")}
    inner = []
    nodes = np.arange(np.prod(np.add(ids.shape, 1))).reshape(np.add(ids.shape, 1))
    unit = np.eye(3, dtype=int)
    for d in range(3):
        u, v, w = unit[[d, (d+1)%3, (d+2)%3]]
        for sign in (1, -1):
            nbr = pads[tuple((cells + 1 + sign*u).T)]
            base = cells + (u if sign == 1 else 0)
            offsets = [0, v, v+w, w] if sign == 1 else [0, w, v+w, v]
            quad = np.column_stack([nodes[tuple((base+delta).T)] for delta in offsets])
            if sign == 1:
                inner.append(np.column_stack((np.where(nbr>=0)[0], nbr[nbr>=0], quad[nbr>=0])))
            edge = ("inlet" if sign == -direction else "outlet") if axis == d else "far"
            for code, patch in ((-1, "hull"), (-2, edge)):
                patches[patch].append(np.column_stack((np.where(nbr==code)[0], quad[nbr==code])))
    inside = np.concatenate(inner)
    inside = inside[np.lexsort((inside[:, 1], inside[:, 0]))]
    faces = [inside[:, 2:]]
    owners = [inside[:, 0]]
    offset = len(inside)
    patch_rows = []
    for key, arrays in patches.items():
        a = np.concatenate(arrays)
        kind = dict(far="symmetry", hull="wall").get(key, "patch")
        patch_rows.append(f"{key}\n{{ type {kind}; nFaces {len(a)}; startFace {offset}; }}")
        faces.append(a[:, 1:])
        owners.append(a[:, 0])
        offset += len(a)
    flat = np.concatenate(faces)
    used, idx = np.unique(flat.ravel(), return_inverse=True)
    pts = np.array(np.meshgrid(*xyz, indexing="ij")).reshape(3, -1).T[used]
    _write(dst/"points", "vectorField", _items(["(%.10g %.10g %.10g)" % tuple(x) for x in pts]))
    _write(dst/"faces", "faceList", _items(["4(%d %d %d %d)" % tuple(x) for x in idx.reshape(-1, 4)]))
    _write(dst/"owner", "labelList", _items(list(map(str, np.concatenate(owners)))))
    _write(dst/"neighbour", "labelList", _items(list(map(str, inside[:, 1]))))
    _write(dst/"boundary", "polyBoundaryMesh", _items(patch_rows))


def _case(path, axis, speed, stop, pressure="PCG"):
    U = "(" + " ".join(map(str, np.eye(3)[axis]*speed)) + ")"
    k = 1.5 * (0.03*abs(speed))**2
    eps = 0.09**0.75 * k**1.5 / 0.015
    for field, dim, val, bc in [
            ("U", "1 -1", U, "noSlip"), ("p", "2 -2", 0, "zeroGradient"),
            ("k", "2 -2", k, "kqRWallFunction"), ("epsilon", "2 -3", eps, "epsilonWallFunction"),
            ("nut", "2 -1", 0, "nutkWallFunction")]:
        fixed = f"fixedValue; value uniform {val}"
        inlet, outlet = fixed, "zeroGradient"
        if field == "p":
            inlet, outlet = outlet, fixed
        if field == "nut":
            inlet = outlet = "calculated; value uniform 0"
        if field in ("nut", "k", "epsilon"):
            bc += f"; value uniform {val}"
        _write(path/"0"/field, "volVectorField" if field == "U" else "volScalarField",
               f"""dimensions [0 {dim} 0 0 0 0];
internalField uniform {val};
boundaryField
{{
 inlet {{ type {inlet}; }}
 outlet {{ type {outlet}; }}
 far {{ type symmetry; }}
 hull {{ type {bc}; }}
}}""")
    _write(path/"constant/transportProperties", "dictionary",
           "transportModel Newtonian;\nnu [0 2 -1 0 0 0 0] 1e-6;")
    _write(path/"constant/turbulenceProperties", "dictionary",
           "simulationType RAS;\nRAS { RASModel kEpsilon; turbulence on; printCoeffs on; }")
    _write(path/"system/controlDict", "dictionary", f"""application simpleFoam;
startFrom startTime;
startTime 0;
stopAt endTime;
endTime {stop};
deltaT 1;
writeControl timeStep;
writeInterval {stop};
writeFormat binary;
runTimeModifiable false;
functions {{
 drag {{
 type forces;
 libs ("libforces.so");
 patches (hull);
 rho rhoInf;
 rhoInf 1000;
 CofR (0 0 0);
 writeControl timeStep;
 writeInterval 1;
 log false;
 }}
}}""")
    _write(path/"system/fvSchemes", "dictionary", """ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; }
divSchemes
{
 default none;
 div(phi,U) bounded Gauss upwind;
 div(phi,k) bounded Gauss upwind;
 div(phi,epsilon) bounded Gauss upwind;
 div((nuEff*dev2(T(grad(U))))) Gauss linear;
}
laplacianSchemes { default Gauss linear orthogonal; }
interpolationSchemes { default linear; }
snGradSchemes { default orthogonal; }
wallDist { method meshWave; }""")
    p_solver = {
        "PCG": "solver PCG; preconditioner DIC;",
        "GAMG": ("solver GAMG; smoother GaussSeidel; cacheAgglomeration true; "
                 "agglomerator faceAreaPair; nCellsInCoarsestLevel 30; mergeLevels 1;"),
    }[pressure]
    _write(path/"system/fvSolution", "dictionary", """solvers
{
 p { PRESSURE_SOLVER tolerance 1e-8; relTol 0.001; }
 "(U|k|epsilon)" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0.05; }
}
SIMPLE { nNonOrthogonalCorrectors 0; }
relaxationFactors { fields { p 0.12; } equations { U 0.35; k 0.35; epsilon 0.35; } }""".replace("PRESSURE_SOLVER", p_solver))


if __name__ == "__main__":
    import shutil
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--pitch", type=float, default=.02)
    parser.add_argument("--refinement", type=int, default=1, help="Integer subdivision of frozen --pitch geometry")
    parser.add_argument("--near-hull", action="store_true", help="Refine inner bands with aspect-limited outer intervals")
    parser.add_argument("--historical", action="store_true", help="Reproduce old voxel closing and uncapped domain growth")
    parser.add_argument("--axes", type=int, nargs="+", choices=[0, 1, 2], default=[0, 1, 2])
    parser.add_argument("--directions", type=int, nargs="+", choices=[-1, 1], default=[1])
    parser.add_argument("--pressure", choices=["PCG", "GAMG"], default="PCG")
    parser.add_argument("--steps", type=int, default=550)
    parser.add_argument("--speeds", type=float, nargs="+", default=[.25, .5, .75])
    args = parser.parse_args()
    if args.refinement < 1 or not 0 < args.pitch <= .05 or args.steps < 100 or not all(0 < v < np.inf for v in args.speeds):
        parser.error("Set a positive pitch up to 0.05 m, at least 100 iterations and positive speeds")
    xyz, fluid, meta = _mesh(args.pitch, args.refinement, near_hull=args.near_hull, historical=args.historical)
    for d, direction in ((d, sign) for d in args.axes for sign in args.directions):
        for i, magnitude in enumerate(args.speeds):
            speed = magnitude * direction
            case = args.out / f"{d}_{speed:g}"
            case.mkdir(parents=True, exist_ok=False)
            if i == 0:
                base = case / "constant/polyMesh"
                _poly(case, xyz, fluid, d, direction)
            else:
                shutil.copytree(base, case / "constant/polyMesh")
            _case(case, d, speed, args.steps, args.pressure)
            (case / "input.json").write_text(json.dumps(dict(meta, axis=d, speed=speed, steps=args.steps, pressure=args.pressure)))
