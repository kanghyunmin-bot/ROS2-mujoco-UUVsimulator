"""Isaac Sim 6 CPU PhysX rigid integration, with every world wrench supplied."""
from pathlib import Path
import sys
import time

source, output = map(Path, sys.argv[1:])
sys.argv[:] = sys.argv[:1]
if output.exists():
    raise FileExistsError(output)
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
try:
    import numpy as np
    import omni.usd
    import omni.physics.tensors as tensors
    from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
    from isaacsim.core.simulation_manager import SimulationManager as sm

    with source.open() as f:
        n, dt, mass, *inertia = map(float, f.readline().split())
        loads = np.loadtxt(f, dtype=np.float32)
    n = int(n)
    assert loads.shape == (n, 6)
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.Scene.Define(stage, "/physicsScene").CreateGravityMagnitudeAttr(0.)
    box = UsdGeom.Cube.Define(stage, "/Body")
    box.CreateSizeAttr(.1)
    prim = box.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    rb = UsdPhysics.RigidBodyAPI.Apply(prim)
    rb.CreateRigidBodyEnabledAttr(True)
    rb.CreateKinematicEnabledAttr(False)
    prop = UsdPhysics.MassAPI.Apply(prim)
    prop.CreateMassAttr(mass)
    prop.CreateCenterOfMassAttr(Gf.Vec3f(0.))
    prop.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    prop.CreatePrincipalAxesAttr(Gf.Quatf(1.))
    phys = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    phys.CreateDisableGravityAttr(True)
    phys.CreateLinearDampingAttr(0.)
    phys.CreateAngularDampingAttr(0.)
    phys.CreateSleepThresholdAttr(0.)
    phys.CreateStabilizationThresholdAttr(0.)
    phys.CreateRetainAccelerationsAttr(False)
    phys.CreateEnableGyroscopicForcesAttr(True)
    sm.setup_simulation(dt=dt, device="cpu")
    sm.initialize_physics()
    print("Actual physics dt", sm.get_physics_dt(), flush=True)
    from isaacsim.core.experimental.utils.stage import get_stage_id
    view = tensors.create_simulation_view("numpy", stage_id=get_stage_id(stage), backend="physx")
    body = view.create_rigid_body_view("/Body")
    assert body.count == 1
    ids = np.array([0], dtype=np.uint32)
    np.testing.assert_allclose(body.get_masses().reshape(-1), [mass], rtol=1.e-6)
    np.testing.assert_allclose(body.get_inertias().reshape(3, 3), np.diag(inertia), rtol=1.e-6)
    np.testing.assert_allclose(body.get_transforms()[0], [0, 0, 0, 0, 0, 0, 1], atol=1.e-7)
    np.testing.assert_allclose(body.get_velocities(), 0., atol=1.e-7)
    forces, torques = (np.ascontiguousarray(a) for a in np.split(loads, 2, axis=1))
    states = np.empty((n, 14), dtype=float)
    initial = sm.get_simulation_time()
    start = time.perf_counter()
    for i in range(n):
        point = body.get_transforms()[:, :3].copy()
        body.apply_forces_and_torques_at_position(forces[i:i+1], torques[i:i+1], point, ids, True)
        sm.step(steps=1, update_fabric=False)
        states[i, 0] = sm.get_simulation_time()-initial
        states[i, 1:8] = body.get_transforms()[0]
        states[i, 8:] = body.get_velocities()[0]
    print("ISAAC_REPLAY", n, "steps in", time.perf_counter()-start, "s", states[-1], flush=True)
    np.testing.assert_allclose(states[:, 0], dt*np.arange(1, n+1), rtol=0., atol=1.e-7)
    with output.open("x") as f:
        np.savetxt(f, states)
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
