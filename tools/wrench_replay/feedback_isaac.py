"""Apply the common underwater model to the actual Isaac PhysX state."""
import argparse
from pathlib import Path
import sys
import time

_entry = time.monotonic_ns()
import feedback_timing as trace
from feedback_common import read, wrench

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("source", type=Path)
parser.add_argument("output", type=Path)
parser.add_argument("--render-dir", type=Path, help="New directory for offscreen RGB evidence")
options = parser.parse_args()
source, output, render_dir = options.source, options.output, options.render_dir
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

    values = read(source)
    n, dt, mass, inertia = values['n'], values['dt'], values['mass'], values['inertia']
    if render_dir is not None:
        if n != 2000 or not np.isclose(dt, .0005, rtol=0., atol=1.e-12):
            raise ValueError("Rendering requires exactly 2000 physics steps at 0.5 ms")
        if render_dir.exists() or render_dir.resolve() == output.resolve():
            raise FileExistsError("Render evidence directory must be a new, distinct path")
        render_dir.mkdir(parents=True, exist_ok=False)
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
    if render_dir is not None:
        import hashlib
        import json
        import omni.replicator.core as rep
        from PIL import Image
        from pxr import UsdLux

        # The visible cube is the existing PhysX body; no external assets.
        box.CreateDisplayColorAttr([Gf.Vec3f(.8, .16, .08)])
        camera = UsdGeom.Camera.Define(stage, "/RenderCamera")
        eye = Gf.Vec3d(.75, .75, .55)
        view = Gf.Matrix4d().SetLookAt(eye, Gf.Vec3d(0., 0., 0.), Gf.Vec3d(0., 0., 1.))
        camera.AddTransformOp().Set(view.GetInverse())
        light = UsdLux.DomeLight.Define(stage, "/RenderLight")
        light.CreateIntensityAttr(1000.)
        backdrop = UsdGeom.Cube.Define(stage, "/RenderBackdrop")
        backdrop.CreateSizeAttr(1.)
        backdrop.AddTranslateOp().Set(Gf.Vec3d(0., 0., -.35))
        backdrop.AddScaleOp().Set(Gf.Vec3f(3., 3., .02))
        backdrop.CreateDisplayColorAttr([Gf.Vec3f(.35, .45, .55)])
        rep.orchestrator.set_capture_on_play(False)
        render_product = rep.create.render_product("/RenderCamera", (640, 480))
        annotator = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu")
        annotator.attach([render_product])
    sm.setup_simulation(dt=dt, device="cpu")
    if render_dir is not None:
        sm.enable_fabric(True)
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
    states = np.empty((n, 14), dtype=float)
    initial = sm.get_simulation_time()
    if render_dir is not None:
        def capture_rgb():
            # A zero-delta render refreshes the sensor without advancing physics.
            before_time = sm.get_simulation_time()
            before_steps = sm.get_num_physics_steps()
            before_pose = body.get_transforms().copy()
            before_velocity = body.get_velocities().copy()
            rep.orchestrator.step(delta_time=0.0, pause_timeline=False, rt_subframes=1, wait_for_render=True)
            if sm.get_simulation_time() != before_time or sm.get_num_physics_steps() != before_steps:
                raise RuntimeError("Offscreen capture advanced the physics timeline")
            np.testing.assert_array_equal(body.get_transforms(), before_pose)
            np.testing.assert_array_equal(body.get_velocities(), before_velocity)
            frame = np.asarray(annotator.get_data())
            if frame.ndim != 3 or frame.shape[:2] != (480, 640) or frame.shape[2] not in (3, 4):
                raise RuntimeError(f"No complete RGB frame: shape={frame.shape}")
            if frame.dtype != np.uint8:
                raise RuntimeError(f"Unexpected RGB frame type: {frame.dtype}")
            rgb = np.ascontiguousarray(frame[:, :, :3])
            if int(rgb.max()) - int(rgb.min()) < 5:
                raise RuntimeError("Offscreen RGB frame is blank or uniform")
            return rgb

        # Warm RTX without advancing the physics clock. Cold annotators may
        # return empty data for several render requests.
        warmup_time = sm.get_simulation_time()
        warmup_steps = sm.get_num_physics_steps()
        ready = False
        for _ in range(12):
            try:
                capture_rgb()
                ready = True
                break
            except RuntimeError as exc:
                if "frame" not in str(exc).lower() and "rgb" not in str(exc).lower():
                    raise
        if not ready or sm.get_simulation_time() != warmup_time or sm.get_num_physics_steps() != warmup_steps:
            raise RuntimeError("Offscreen renderer failed to produce a valid warmup frame")
        frame_rows = []
        first_frame = last_frame = None
        first_physics_step = sm.get_num_physics_steps()
    samples = trace.begin()
    trace.mark(samples)
    start = time.perf_counter()
    for i in range(n):
        transform = body.get_transforms()
        twist = body.get_velocities()[0]
        force, torque = wrench(transform[0,3:7], twist[:3], twist[3:], values['motors'][i], values['current'],
                               values['linear'], values['quadratic'], values['lever'], values['lift'], values['weight'])
        point = transform[:, :3].copy()
        forces = np.asarray([force], dtype=np.float32)
        torques = np.asarray([torque], dtype=np.float32)
        body.apply_forces_and_torques_at_position(forces, torques, point, ids, True)
        capture_due = render_dir is not None and (i + 1) % 100 == 0
        sm.step(steps=1, update_fabric=capture_due)
        if capture_due:
            frame = capture_rgb()
            if first_frame is None:
                first_frame = frame.copy()
            last_frame = frame.copy()
            frame_rows.append(dict(physics_step=i + 1, sim_time_s=float(sm.get_simulation_time() - initial),
                                   sha256=hashlib.sha256(frame.tobytes()).hexdigest(),
                                   minimum=int(frame.min()), maximum=int(frame.max()), mean=float(frame.mean())))
        states[i, 0] = sm.get_simulation_time()-initial
        states[i, 1:8] = body.get_transforms()[0]
        states[i, 8:] = body.get_velocities()[0]
        trace.mark(samples)
    elapsed = time.perf_counter() - start
    trace.finish(samples, output, _entry)
    print("ISAAC_REPLAY", n, "steps in", elapsed, "s", states[-1], flush=True)
    np.testing.assert_allclose(states[:, 0], dt*np.arange(1, n+1), rtol=0., atol=1.e-7)
    if render_dir is not None:
        if len(frame_rows) != 20 or sm.get_num_physics_steps() - first_physics_step != n:
            raise RuntimeError("Frame count or physics step count did not match the experiment")
        Image.fromarray(first_frame).save(render_dir / "first.png")
        Image.fromarray(last_frame).save(render_dir / "last.png")
        summary = dict(render_mode="offscreen RGB", resolution=[640, 480], sensor_rate_hz=20,
                       physics_steps=n, physics_dt_s=dt, sim_duration_s=float(states[-1, 0]),
                       measured_loop_wall_s=elapsed, renderer_warmup_included=False,
                       physical_device="CPU PhysX", frame_count=len(frame_rows), frames=frame_rows,
                       unique_frame_hashes=len({row["sha256"] for row in frame_rows}),
                       render_camera="/RenderCamera", render_product="Replicator RGB",
                       note="Rendered reduced cube proxy, not a BlueROV2 camera or full underwater scene.")
        (render_dir / "frames.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
        annotator.detach([render_product])
        render_product.destroy()
    with output.open("x") as f:
        np.savetxt(f, states)
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
