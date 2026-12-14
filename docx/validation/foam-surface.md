# Candidate wetted-surface audit

The 15 `body_material_*.obj` visual meshes are a candidate for an open-frame
CFD boundary. The scene positions them 0.0725 m above the hull origin. Moving
propellers are excluded. Existing `tools/foam_hull.py` uses the same source
files but recenters, voxelizes, fills holes and closes narrow gaps. Its coarse
voxel boundary is a screening proxy and its result does not establish mesh
convergence or an accurate frame opening.

The new audit concatenates the source triangles without repair or closing,
translates the source bounding-box center to the origin as in the older CFD
tool, and exports a binary STL. This is a visual-surface candidate, not a
validated physical CAD model. Binary STL rounds coordinates to float32. The
report records source hashes, the translation, revision, working-tree status,
output hash, and exact-coordinate topology of each input and the exported
STL. Source meshes are not modified. The input list and output STL are fixed
across any later grid study. An existing output directory is rejected.

The audit counts boundary and nonmanifold edges, duplicate and zero-area
triangles, inconsistent edge winding, and connected vertex components.
Exact-coordinate identification is used solely for counting. It does not
repair the STL or merge near-duplicate coordinates. Results cannot detect
triangle intersections, overlapping closed shells, small gaps, or distinguish
correct outward normals from consistently inward normals. Openings in a visual
mesh do not by themselves establish that water can pass through the actual
vehicle. The separately configured eight sealed primitives approximate
displacement for hydrostatics and must not be substituted for a wetted
surface or inferred from this triangle soup.

Run preparation in a fresh experiment directory outside Git, after station
timing has finished. The project environment already contains the required
Trimesh, NumPy and SciPy packages.

```bash
cd /home/khm/UUV-SIM/main
out=/home/khm/UUV-SIM/stage3-cpu-b9e6db6/cfd-surface
.venv/bin/python tools/audit_foam_surface.py "$out"
source /home/khm/UUV-SIM/stage2-ff51c74/cfd/foam-env.sh
(cd "$out" && surfaceCheck candidate.stl > surfaceCheck.log 2>&1)
```

Review the report, OpenFOAM's `surfaceCheck.log` and the geometry visually
before attempting `snappyHexMesh`. Diagnose defects against the source parts.
A mesh-quality check, domain and boundary-condition study, force convergence,
systematic grid refinement and independent physical evidence remain needed
before accepting coefficients. Do not replace the checked-in vehicle profiles
with results from an unqualified candidate.

## First surface audit on 2026-12-14

The fixed, unfilled candidate had SHA-256
`8bea85ed681d3c588ebe6141b55bbb6cf448adf5edfea10aab2377389df5e1f2`.
OpenFOAM v1912 `surfaceCheck` found 296,959 single-face edges and 334
edges shared by more than two faces out of 609,835. It identified 21,447
disconnected parts. This fails the closure check even though individual
triangles passed the legality check. Run the command inside the result
directory to contain the diagnostic OBJ and VTP files. Repair requires
component identity and a distinction between intended water passages and
missing faces. No coefficients, force convergence or grid independence
are inferred from this geometry. The archived voxel mesh series remains
a separate, non-monotone sensitivity check.
