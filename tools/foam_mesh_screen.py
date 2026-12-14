"""Prepare bounded snappyHexMesh geometry-screen cases without running solvers.

The fixed experimental STL remains unchanged across three surface refinement
levels. A successful checkMesh does not validate this simplified hull, the
fluid domain, surface resolution, CFD accuracy or grid independence.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
EXPECTED = '12c0193965c610164b6d9ce2c771efccd2236d2af3ce83a460885276290dcfd0'
DEFAULT = ROOT.parent/'stage6-ee8569c/geometry-proxy-3/candidate.stl'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def foam(name, body):
    return f'FoamFile\n{{\n version 2.0; format ascii; class dictionary; object {name};\n}}\n{body}\n'


def case_text(level):
    if level not in (1, 2, 3):
        raise ValueError('Expected refinement level 1, 2 or 3')
    block = '''convertToMeters 1;
vertices ((-1 -0.75 -0.6) (1 -0.75 -0.6) (1 0.75 -0.6) (-1 0.75 -0.6)
          (-1 -0.75 0.6) (1 -0.75 0.6) (1 0.75 0.6) (-1 0.75 0.6));
blocks (hex (0 1 2 3 4 5 6 7) (24 18 14) simpleGrading (1 1 1));
edges ();
boundary (farfield { type patch; faces ((0 4 7 3) (1 2 6 5) (0 1 5 4)
                                       (3 7 6 2) (0 3 2 1) (4 5 6 7)); });
mergePatchPairs ();
'''
    snappy = f'''#includeEtc "caseDicts/mesh/generation/snappyHexMeshDict.cfg"
castellatedMesh true;
snap true;
addLayers false;
geometry {{ candidate.stl {{ type triSurfaceMesh; name hull; }} }}
castellatedMeshControls
{{
    maxLocalCells 600000;
    maxGlobalCells 600000;
    minRefinementCells 0;
    nCellsBetweenLevels 2;
    resolveFeatureAngle 30;
    features ();
    refinementSurfaces {{ hull {{ level ({level} {level}); patchInfo {{ type wall; }} }} }}
    refinementRegions {{}}
    locationInMesh (0.83 0.62 0.42);
    allowFreeStandingZoneFaces true;
}}
snapControls {{ nSmoothPatch 3; tolerance 2.0; nSolveIter 50; nRelaxIter 5; nFeatureSnapIter 10;
               implicitFeatureSnap true; explicitFeatureSnap false; multiRegionFeatureSnap false; }}
addLayersControls {{ layers {{}} }}
meshQualityControls {{ #includeEtc "caseDicts/mesh/generation/meshQualityDict.cfg" }}
writeFlags (scalarLevels);
mergeTolerance 1e-6;
'''
    # Explicitly put the include directive on its own line for the OpenFOAM lexer.
    snappy = snappy.replace('meshQualityControls { #includeEtc "caseDicts/mesh/generation/meshQualityDict.cfg" }',
                            'meshQualityControls\n{\n#includeEtc "caseDicts/mesh/generation/meshQualityDict.cfg"\n}')
    control = '''application snappyHexMesh;
startFrom startTime; startTime 0; stopAt endTime; endTime 1; deltaT 1;
writeControl timeStep; writeInterval 1; writeFormat ascii; runTimeModifiable false;
'''
    schemes = '''ddtSchemes { default steadyState; }
gradSchemes { default Gauss linear; }
divSchemes { default none; }
laplacianSchemes { default Gauss linear corrected; }
interpolationSchemes { default linear; }
snGradSchemes { default corrected; }
'''
    solution = '''solvers
{
    "(cellDisplacement|pointDisplacement)" { solver GAMG; smoother GaussSeidel; tolerance 1e-7; relTol 0; }
}
'''
    return {f'system/{name}': foam(name, body) for name,body in
            (('blockMeshDict',block),('snappyHexMeshDict',snappy),('controlDict',control),
             ('fvSchemes',schemes),('fvSolution',solution),
             ('meshQualityDict','#includeEtc "caseDicts/mesh/generation/meshQualityDict.cfg"'))}


def prepare(output, source=DEFAULT):
    source, output = Path(source), Path(output)
    if not source.is_file() or digest(source) != EXPECTED:
        raise ValueError('Candidate STL is missing or differs from the fixed surface hash')
    output.mkdir(parents=True, exist_ok=False)
    rows = []
    for level in (1, 2, 3):
        case = output / f'level-{level}'
        (case/'system').mkdir(parents=True)
        (case/'constant/triSurface').mkdir(parents=True)
        shutil.copyfile(source,case/'constant/triSurface/candidate.stl')
        if digest(case/'constant/triSurface/candidate.stl') != EXPECTED:
            raise RuntimeError('Surface copy changed')
        for name, text in case_text(level).items():
            (case/name).write_text(text)
        rows.append(dict(level=level,surface_sha256=EXPECTED,base_cells=[24,18,14],
                         base_spacing_m=[2/24,1.5/18,1.2/14],
                         nominal_surface_spacing_m=[2/24/(2**level),1.5/18/(2**level),1.2/14/(2**level)]))
    git = lambda *args: subprocess.check_output(['git','-C',str(ROOT),*args],text=True).strip()
    manifest = dict(created_utc=datetime.now(timezone.utc).isoformat(), revision=git('rev-parse','HEAD'),
                    working_tree_status=git('status','--short'),tool_sha256=digest(Path(__file__).resolve()),
                    surface_source=str(source.resolve()),surface_sha256=EXPECTED,cases=rows,
                    domain_m=[[-1.,-.75,-.6],[1.,.75,.6]],max_cells=600000,
                    location_in_mesh_m=[.83,.62,.42], snap=True,layers=False,solver='none',
                    caveats=['Experimental collision-proxy surface, not measured CAD.',
                             'Small domain and no boundary-layer mesh. Mesh screening only.',
                             'Cell count and nominal surface spacing do not establish actual local resolution.',
                             'No force, drag, grid convergence or profile result follows from this screen.'])
    (output/'manifest.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path,help='New output directory')
    parser.add_argument('--surface',type=Path,default=DEFAULT)
    args=parser.parse_args()
    result=prepare(args.output,args.surface)
    print(f"Prepared {len(result['cases'])} bounded mesh cases with surface {result['surface_sha256']}")


if __name__ == '__main__':
    main()
