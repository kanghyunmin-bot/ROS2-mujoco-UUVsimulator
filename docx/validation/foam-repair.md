# Collision-proxy candidate for surface meshing

The raw visual-mesh candidate failed closure in the [surface audit](foam-surface.md).
This experiment uses a different and deliberately simplified geometry. It is
built from the checked-in BlueROV2 collision primitives in
`scenes/bluerov2/vehicle_body.xml`. It does not repair the original visual
mesh and does not establish a measured wetted surface.

## Construction

Each of the electronics and battery tube assemblies comprises a cylindrical
body and two end caps. The tool checks that each group has equal radius,
matching orientation, a common axis and touching, nonoverlapping axial
intervals before replacing it with one capped cylinder. It generates the
cylinder from the recorded radius and combined extent. The nominal surface
uses 32 radial segments. The largest radial sagitta is about 0.294 mm for the
61 mm electronics radius. A polygonal approximation has less cross-sectional
area than the ideal cylinder. Treat section count as a geometry parameter and
hold the exact STL hash fixed while studying volume-mesh resolution.

The other primitives are the port and starboard frame boxes and the two foam
boxes. Each foam block overlaps its corresponding frame rail in the MJCF.
The first candidate exported all six closed solids separately. OpenFOAM
reported 23 surface intersections, so it is not a valid combined boundary.

The second candidate performs an exact axis-aligned union of each overlapping
rail/foam pair. It partitions space along the original box faces, keeps the
union's exterior faces, and removes internal faces. This operation does not
snap vertices, inflate the solids, use a convex hull, fill voids or close the
space between rails. The result has two tube components and two frame/foam
components. The exact box union has a unit test against the sum of the two box
volumes minus their overlap.

## Result on 14 December 2026

OpenFOAM v1912 `surfaceCheck -checkSelfIntersection` reported the following.
The raw files, generated STL and diagnostics are in the machine-local result
directories under `/home/khm/UUV-SIM/stage6-ee8569c/`.

| Candidate | Triangles | Closed components | Illegal triangles | Self-intersections | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| `geometry-proxy-1` separate boxes | 304 | 6 | 0 | 23 | Failed |
| `geometry-proxy-2` rail/foam unions | 424 | 4 | 0 | None detected | Passed these surface checks |

The second candidate had no exact-coordinate boundary, nonmanifold or
inconsistent-winding edges in the additional audit. Its minimum reported
triangle-quality value was recorded in `surfaceCheck.log`. Its SHA-256 is
`12c0193965c610164b6d9ce2c771efccd2236d2af3ce83a460885276290dcfd0`.
The tool records each component, model inputs, triangle count, bounds, and
hashes in `report.json`. Four focused tests passed.

The candidate omits thrusters, sensor housings, cables and detailed frame
members. The collision boxes are simplified contact priors. Tube end-cap
fusion and rail/foam union express those supplied primitives, but they do not
validate the exposed shape of the actual vehicle. The candidate also omits
any modeled propeller wash or tether. The two lateral openings in this model
only describe its simplified two-rail geometry. They do not establish the
actual frame's wetted area or flow paths. Surface closure and lack of detected
intersection are necessary checks, not evidence of physical accuracy, usable
volume-mesh quality, boundary-condition adequacy or grid independence. Do not
replace the existing profile or infer new force coefficients from this result.

## Reproduce and inspect

Run in an unused directory, after station measurements finish. Source files
and previous evidence remain unchanged.

```bash
cd /home/khm/UUV-SIM/main
.venv/bin/python -m pytest -q tests/test_foam_repair_surface.py
out=/home/khm/UUV-SIM/stage6-ee8569c/geometry-proxy-reproduce
.venv/bin/python tools/foam_repair_surface.py "$out" --sections 32 --union-rails
source /home/khm/UUV-SIM/stage2-ff51c74/cfd/foam-env.sh
(cd "$out" && surfaceCheck -checkSelfIntersection candidate.stl > surfaceCheck.log 2>&1)
```

The next geometry qualification step is a visual inspection against a
properly sourced open-frame CAD model and assessment of omitted hardware.
A separate meshing study must preserve this exact surface across mesh levels,
check domain sensitivity and `checkMesh`, and report force convergence before
considering any coefficient. The current candidate remains experimental.

## Bounded volume-mesh screen

The following serial screen uses the fixed `geometry-proxy-3` surface hash,
a common 24 × 18 × 14 background grid and three surface-refinement levels.
The domain spans 2.0 × 1.5 × 1.2 m, snapping is enabled, layers are disabled,
and the maximum cell setting is 600,000. This small domain is intended for
mesh inspection. It is not an established flow domain. Each level is generated
from the same STL. No flow solver runs.

On 14 December 2026, `blockMesh` and `snappyHexMesh` completed at all three
levels. `checkMesh -allTopology -allGeometry` returned process exit code zero
but printed failed checks at every level. The table reports the actual text
rather than treating the exit code as a pass.

| Surface level | Cells | Concave cells | Other reported failure | Result |
| --- | ---: | ---: | --- | --- |
| 1 | 7,094 | 169 | None | Failed 1 mesh check |
| 2 | 12,960 | 689 | 1 skew face, max 4.46564 | Failed 2 mesh checks |
| 3 | 32,272 | 2,487 | None | Failed 1 mesh check |

All three cases report one connected fluid region and use one named `hull`
patch. An independent edge-connected component check on the output hull patch
found 1, 3 and 4 components at levels 1, 2 and 3 respectively. Every counted
edge had two incident faces. The source has four components, so only level 3
recovers that count. Equal component count alone does not establish their
identity, the accuracy of the represented geometry or preservation of open
passages. The component-check script and results are retained at
`stage6-ee8569c/check-components.py` and `stage6-ee8569c/mesh-components.txt`.
The coarsest hull patch has x bounds
approximately −0.197 to 0.199 m, compared with the source bounds −0.222 to
0.222 m. Snapping emitted point-displacement warnings at several levels.
The differences in actual boundary representation and the failed quality
checks disqualify these meshes. No threshold was relaxed.

The first attempt could not load the system SCOTCH libraries. The second used
bundled dummy decomposition libraries for serial execution but lacked the
`meshQualityDict` required by the bundled template. The third attempt added
the dictionary and ran the screen. All attempts and their logs remain under
`stage6-ee8569c/geometry-mesh-screen-{1,2,3}`. The isolated serial launcher
prepends the existing distribution's `lib/dummy` and does not use parallel
SCOTCH decomposition.

A future rerun may use a fresh destination after the live timing experiments.
The launcher checks mesh quality, four edge-connected components and two
faces per edge. Separate passage validation is still needed.

```bash
cd /home/khm/UUV-SIM/main
.venv/bin/python -m pytest -q tests/test_foam_mesh_screen.py tests/test_foam_repair_surface.py
export FOAM_ENV=/home/khm/UUV-SIM/stage2-ff51c74/cfd/foam-env.sh
root=/home/khm/UUV-SIM/stage6-ee8569c
bash tools/foam_mesh_screen.sh "$root/geometry-mesh-screen-repeat" "$root/geometry-proxy-3/candidate.stl"
```

These observations do not provide flow, force, coefficient, domain-sensitivity
or grid-convergence results. Resolve mesh quality and independently verify
surface-component preservation before considering a flow run.
