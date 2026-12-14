"""Compare resident sealed-solid clipping with CPU across surface crossings."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
import warp as wp

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'uuv_mujoco')]
from physics.warp_displacement import WarpDisplacement
from sim.physics.displacement_geometry import displacement_geometry


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--device',default='cuda:0')
    parser.add_argument('--acceptance',type=Path,default=ROOT / "docx/validation/ut27-data/numeric-gates.json")
    args=parser.parse_args()
    limits=json.loads(args.acceptance.read_text())
    scene=ROOT/'uuv_mujoco/scenes/bluerov2_research_pool_scene.xml'
    profile=ROOT/'uuv_mujoco/config/sim_profiles_bluerov2.json'
    p=json.loads(profile.read_text())
    model=mj.MjModel.from_xml_path(str(scene))
    hull=displacement_geometry(model,mj,p['bluerov2_displacement']['displacement_geoms'])
    samples=[]
    for angle in (0.,.3,-.6,np.pi/2):
        quat=Rotation.from_euler('xyz',[angle,angle/3,-angle/4]).as_quat()
        for z in np.linspace(-.35,.35,141):
            samples.append([.1,-.2,z,*quat])
    rng=np.random.default_rng(791)
    for q,z in zip(Rotation.random(300,random_state=rng).as_quat(),rng.uniform(-.35,.35,300),strict=True):
        samples.append([.1,-.2,z,*q])
    samples=np.array(samples,dtype=np.float32)
    batch=WarpDisplacement(hull,np.arange(len(samples),dtype=np.int32),0.,args.device)
    state=SimpleNamespace(body_q=wp.array(samples,dtype=wp.transform,device=args.device))
    batch.launch(state)
    wp.synchronize_device(args.device)
    fractions=batch.fractions.numpy()
    centers=batch.centroids.numpy()
    expected=[hull.submerged(row[:3].astype(float),Rotation.from_quat(row[3:]).as_matrix(),0.) for row in samples]
    ref_f=np.array([x[0] for x in expected])
    ref_c=np.array([x[1] for x in expected])
    frac_error=np.abs(fractions-ref_f)
    center_error=np.abs(centers-ref_c)
    args.output.mkdir(parents=True,exist_ok=False)
    with (args.output/'samples.csv').open('x',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(['x_m','y_m','z_m','qx','qy','qz','qw','fraction_cpu','fraction_device',
                    'center_cpu_x','center_cpu_y','center_cpu_z','center_device_x','center_device_y','center_device_z'])
        w.writerows(np.column_stack((samples,ref_f,fractions,ref_c,centers)))
    ok_f=frac_error <= limits['atol']['fraction'] + limits['rtol']*np.abs(ref_f)
    ok_c=center_error <= limits['atol']['centroid_m'] + limits['rtol']*np.abs(ref_c)
    rev=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    status=subprocess.check_output(['git','status','--short'],cwd=ROOT,text=True).strip()
    out=dict(created_utc=datetime.now(timezone.utc).isoformat(),revision=rev,working_tree_status=status,
             cpu_freeze=limits['cpu_freeze'],device=str(batch.device),part_count=len(hull.solids),samples=len(samples),
             tolerance=dict(rtol=limits['rtol'],fraction_atol=limits['atol']['fraction'],centroid_atol_m=limits['atol']['centroid_m']),
             max_fraction_error=float(frac_error.max()),max_centroid_component_error_m=float(center_error.max()),
             fraction_failures=int(np.count_nonzero(~ok_f)),centroid_component_failures=int(np.count_nonzero(~ok_c)),
             geometry='Eight visualized sealed proxies, normalized in runtime, flat water plane; no measured CAD or water impact.',
             notes=['Single flat surface, identical geometry and no rigid-body solver, SITL or sensors.',
                    'Exactly dry centroid uses the CPU whole-hull fallback. Box projected widths below 1e-6 of maximum are ignored to reduce cancellation.'],
             profile_sha256=hashlib.sha256(profile.read_bytes()).hexdigest(),scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),
             kernel_sha256=hashlib.sha256((ROOT/'uuv_mujoco/physics/warp_displacement.py').read_bytes()).hexdigest(),
             cpu_reference_sha256=hashlib.sha256((ROOT/'uuv_mujoco/physics/displacement.py').read_bytes()).hexdigest())
    (args.output/'results.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    print(json.dumps(out,indent=2))
    if not ok_f.all() or not ok_c.all():
        raise SystemExit('CPU/device tolerance failure')


if __name__=='__main__':
    main()
