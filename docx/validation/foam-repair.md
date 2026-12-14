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
