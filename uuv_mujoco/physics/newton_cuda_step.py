"""Resident Newton/MJWarp plant and a synchronized single-vehicle sensor mirror."""

from pathlib import Path
import time

import mujoco as mj
import newton
from newton.solvers import SolverMuJoCo
import numpy as np
import warp as wp

from .newton_mujoco_step import _validate_import
from .warp_t200 import WarpT200
from .warp_vehicle_hull import WarpVehicleHull


def _cuda_device(requested="cuda:0"):
    try:
        device = wp.get_device(requested)
    except (RuntimeError, ValueError, IndexError) as exc:
        raise RuntimeError("CUDA unavailable. Check the NVIDIA driver and visible devices or select --device cpu") from exc
    if not device.is_cuda:
        raise RuntimeError("CUDA requested but Warp selected a non-CUDA device")
    return device


@wp.kernel
def _finish_step(ticks: wp.array(dtype=int), motor_dt: wp.array(dtype=float),
                 time_s: wp.array(dtype=float), dt: float, overflow: wp.array(dtype=int),
                 errors: wp.array(dtype=int)):
    i = wp.tid()
    ticks[i] += 1
    # Keep the solver clock bounded by float32 representation error, without
    # adding 0.5 ms to a progressively less precise float on every step.
    time_s[i] = float(ticks[i]) * dt
    motor_dt[i] = -1.0
    errors[i] = errors[i] | overflow[i]


@wp.kernel
def _pack_mirror(
    q: wp.array2d(dtype=float), v: wp.array2d(dtype=float), a: wp.array2d(dtype=float),
    loads: wp.array(dtype=wp.spatial_vector), ctrl: wp.array(dtype=float),
    rpm: wp.array2d(dtype=float), drive: wp.array2d(dtype=float),
    fraction: wp.array(dtype=float), ticks: wp.array(dtype=int),
    errors: wp.array(dtype=int), contacts: wp.array(dtype=int), output: wp.array(dtype=float),
):
    i = wp.tid()
    if i < 7:
        output[i] = q[0, i]
    if i < 6:
        output[7+i] = v[0, i]
        output[13+i] = a[0, i]
        output[19+i] = loads[0][i]
        output[25+i] = ctrl[i]
        output[31+i] = rpm[0, i]
        output[37+i] = drive[0, i]
    if i == 0:
        output[43] = fraction[0]
        output[44] = float(ticks[0])
        output[45] = float(errors[0])
        output[46] = float(contacts[0])


class NewtonCudaPlant:
    """One Newton state pair for independent worlds. No host integration."""

    def __init__(self, model, scene, physics, worlds=1, *, mirror=False, mounts=False):
        self.device = device = _cuda_device()
        if worlds < 1 or (mirror and worlds != 1):
            raise ValueError("The interactive mirror requires exactly one world")
        if model.nu != 6 or model.nq != 13 or model.nv != 12 or model.body(1).name != "base_link":
            raise ValueError("CUDA currently requires the Standard6 free-root model")
        if model.opt.density or model.opt.viscosity:
            raise ValueError("Disable MuJoCo fluid forces before using the Warp hull")
        self.worlds, self.dt = worlds, float(model.opt.timestep)
        template = newton.ModelBuilder()
        SolverMuJoCo.register_custom_attributes(template)
        template.add_mjcf(str(Path(scene).resolve()), ctrl_direct=True)
        builder = newton.ModelBuilder()
        SolverMuJoCo.register_custom_attributes(builder)
        builder.replicate(template, copy_count=worlds, separate_worlds=True)
        ids = np.array([i for i, key in enumerate(builder.body_label) if key.endswith("/base_link")], np.int32)
        if len(ids) != worlds or ids[0] != 0:
            raise ValueError("Missing or reordered Newton hull bodies")
        self.ids = ids
        self.rigid = builder.finalize(device=device)
        # MJWarp can reserve several candidate points per box before filtering.
        # The detailed BlueROV2 frame reaches 50 on a level floor impact, above
        # the auto-sized 48 slots. Keep the overflow guard active on every tick.
        cad = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, "cad_float_port_fore") >= 0
        self.solver = SolverMuJoCo(self.rigid, use_mujoco_cpu=False, use_mujoco_contacts=True,
                                   nconmax=128 if cad else None,
                                   integrator="implicit", density=0., viscosity=0.)
        self.data = self.solver.mjw_data
        if self.solver.use_mujoco_cpu or self.data.qpos.device != device or self.data.nworld != worlds:
            raise RuntimeError("Expected one MJWarp CUDA model per world")
        converted = self.solver.mj_model
        cob = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE, "cob_site")
        if (0 <= cob < converted.nsite and model.site_bodyid[cob] == 1 and cob not in model.actuator_trnid[:, 0]
                and converted.site(cob).name.rsplit("/", 1)[-1].rsplit("_", 1)[0] == "cob_site"):
            # Passive CoB marker is read by the hull from the configured source.
            converted.site_pos[cob] = model.site_pos[cob]
        _validate_import(mj, model, converted)
        self.states = (self.rigid.state(), self.rigid.state())
        self.current = 0
        self.control = self.rigid.control()
        self.hull = WarpVehicleHull(physics.underwater_wrench_runtime, ids, device)
        self.motors = WarpT200(physics.thruster_actuator_runtime, ids, device)
        self.targets = wp.zeros((worlds, model.nu), dtype=float, device=device)
        self.motor_dt = wp.full(worlds, value=-1., dtype=float, device=device)
        self.ticks = wp.zeros(worlds, dtype=int, device=device)
        self.errors = wp.zeros(worlds, dtype=int, device=device)
        self.graphs = {}
        self.steps = 0
        self.mirror = mirror
        self.mounts = None
        if mounts:
            from .warp_mounts import WarpMounts
            self.mounts = WarpMounts(model, device)
        if mirror:
            width = 59 if mounts else 47
            self.output = wp.empty(width, dtype=float, device=device)
            self.staging = wp.empty(width, dtype=float, device="cpu", pinned=True)
            self.view = self.staging.numpy()
        self.com = model.body_ipos[1].copy()
        newton.eval_fk(self.rigid, self.state.joint_q, self.state.joint_qd, self.state)

    @property
    def state(self):
        """Return the current Newton input for the next integration."""
        return self.states[self.current]

    def seed(self, data):
        """Initialize the single live plant or apply an explicit hold/release."""
        if self.worlds != 1:
            raise ValueError("Use independent world initializers for batch mode")
        q, v = data.qpos, data.qvel
        rot = np.empty(9)
        mj.mju_quat2Mat(rot, q[3:7])
        r = rot.reshape(3, 3)
        omega = r @ v[3:6]
        self.state.joint_q.assign(np.r_[q[:3], q[4:7], q[3], q[7:]].astype(np.float32))
        self.state.joint_qd.assign(np.r_[v[:3]+np.cross(omega, r @ self.com), omega, v[6:]].astype(np.float32))
        newton.eval_fk(self.rigid, self.state.joint_q, self.state.joint_qd, self.state)
        self.data.qacc_warmstart.zero_()

    def _enqueue(self, index):
        src, dst = self.states[index], self.states[1-index]
        src.clear_forces()
        self.motors.launch(src, self.control, self.targets, self.motor_dt, self.hull.currents)
        self.hull.launch(src, self.motors.reaction_world)
        self.solver.step(src, dst, self.control, None, self.dt)
        d = self.data
        wp.launch(_finish_step, self.worlds, device=self.device,
                  inputs=[self.ticks, self.motor_dt, d.time, self.dt, d.overflow, self.errors])
        if self.mirror:
            wp.launch(_pack_mirror, 7, device=self.device,
                      inputs=[d.qpos, d.qvel, d.qacc, src.body_f, self.control.mujoco.ctrl, self.motors.rpm,
                              self.motors.drive, self.hull.fractions, self.ticks, self.errors, d.nacon, self.output])
            if self.mounts is not None:
                self.mounts.launch(d, self.output)
            wp.copy(self.staging, self.output)

    def advance(self, graph=True):
        """Issue exactly one integration. Capture never consumes a physical tick."""
        index = self.current
        if graph and self.steps >= 2:
            if index not in self.graphs:
                with wp.ScopedCapture(device=self.device) as capture:
                    self._enqueue(index)
                self.graphs[index] = capture.graph
            wp.capture_launch(self.graphs[index])
        else:
            self._enqueue(index)
        self.current = 1-index
        self.steps += 1


class NewtonCudaStep:
    """Bridge a causal one-step CUDA plant to existing host sensor schedules."""

    resident_cuda = True

    _tick_time = None

    def __init__(self, module, model, data, scene, physics, *, graph, source=None):
        started = time.perf_counter()
        self.mj, self.model, self.graph = module, model, graph
        self.plant = p = NewtonCudaPlant(model, scene, physics, mirror=True, mounts=source is not None)
        self.sample_time = None
        self._during_integration = None
        if source is not None:
            source.device_sample = self._sensor_sample
        self.actuator = physics.thruster_actuator_runtime
        self.wrench = physics.underwater_wrench_runtime
        self.names = sorted(self.actuator.actuator_ids, key=self.actuator.actuator_ids.get)
        self.inputs = wp.empty(8, dtype=float, device="cpu", pinned=True)
        self.host = self.inputs.numpy()
        # A single pinned transfer updates the six PWM targets, elapsed time and
        # voltage atomically in stream order. Captures keep these device views.
        self.device_inputs = wp.empty(8, dtype=float, device=p.device)
        p.targets = self.device_inputs[:6].reshape((1, 6))
        p.motor_dt = self.device_inputs[6:7]
        previous_voltage = p.motors.voltage
        p.motors.voltage = self.device_inputs[7:8]
        p.targets.zero_()
        p.motor_dt.fill_(-1.)
        wp.copy(p.motors.voltage, previous_voltage)
        self.was_held = True
        self.motor_due = False
        self.upload_bytes = 0
        self.sync_s = 0.
        if p.hull.added_mass_active:
            self._inertia_previous_time = None
            self._inertia_paused = False
            self.prepare = self._prepare_with_inertia
        wp.synchronize_device(p.device)
        print(f"[physics] CUDA ready device={p.device} graph={int(graph)}", flush=True)
        print(f"[physics] name={p.device.name} "
              f"solver=Newton/MJWarp worlds=1 sensor_mounts={int(source is not None)} setup_s={time.perf_counter()-started:.3f}", flush=True)

    def __getattr__(self, name):
        return getattr(self.mj, name)

    def _sensor_sample(self, stamp):
        if stamp != self.sample_time:
            return None
        return self.plant.view[47:59]

    def prepare(self, data, due, dt):
        """Upload new commands only on the actual motor schedule."""
        p = self.plant
        held = bool(self.wrench.initial_depth_hold.get("active", False))
        if held or self.was_held:
            p.seed(data)
        self.was_held = held
        self.motor_due = due
        if not due:
            return
        a = self.actuator
        from sim.physics.thruster_voltage import update_supply_voltage
        update_supply_voltage(a.perf_cfg, float(data.time))
        self.host[:6] = [a.target[name] for name in self.names]
        self.host[6:] = dt, a.perf_cfg["selected_voltage"]
        wp.copy(self.device_inputs, self.inputs)
        self.upload_bytes += 32

    def pause_inertia_history(self):
        """Reseed the optional acceleration history after any paused tick."""
        if self.plant.hull.added_mass_active:
            self._inertia_paused = True

    def _prepare_with_inertia(self, data, due, dt):
        """Match CPU sample-time and hold-release history for the next step."""
        p = self.plant
        now = float(data.time)
        if not np.isfinite(now):
            raise ValueError("Added-mass history requires finite simulation time")
        previous = self._inertia_previous_time
        held = bool(self.wrench.initial_depth_hold.get("active", False))
        release = self.was_held and not held
        elapsed = now - previous if previous is not None else 0.0
        if previous is not None and (not np.isfinite(elapsed) or not np.isclose(elapsed, p.dt, rtol=1e-7, atol=1e-9)):
            raise ValueError("CUDA added-mass path cannot resynchronize an external clock discontinuity")
        continuous = previous is not None and not self._inertia_paused and not release
        p.hull.set_history_interval(elapsed if continuous else 0.0)
        self._inertia_previous_time = now
        self._inertia_paused = False
        return type(self).prepare(self, data, due, dt)

    def mj_step(self, model, data):
        """Mirror the free state, site commands and instrumentation after one GPU integration."""
        if model is not self.model or model.opt.timestep != self.plant.dt or np.any(data.qfrc_applied):
            raise ValueError("Expected unchanged scene, timestep and Cartesian loading")
        p = self.plant
        p.advance(self.graph)
        try:
            # Only independent work from the previous, validated step belongs
            # here. The pinned mirror is unavailable until this stream joins.
            if self._during_integration is not None:
                self._during_integration()
        finally:
            started = time.perf_counter()
            wp.synchronize_stream(wp.get_stream(p.device))
            self.sync_s += time.perf_counter() - started
        journal = getattr(self, "job_trace", None)
        if journal is not None:
            started = time.perf_counter()
        view = p.view
        if (not np.isfinite(view).all() or view[44] != p.steps or view[45] or view[46] > p.data.naconmax):
            raise RuntimeError(f"Invalid MJWarp output at tick {p.steps}, counter/overflow/contacts {view[44:47]}")
        data.qpos[:7] = view[:7]
        data.qvel[:6] = view[7:13]
        data.qacc[:6] = view[13:19]
        data.xfrc_applied[1] = view[19:25]
        data.ctrl[:] = view[25:31]
        data.time += p.dt
        if self._tick_time is not None:
            data.time = self._tick_time(data.time)
        self.sample_time = data.time
        self.wrench.last_buoy_force[2] = p.hull.lift * view[43]
        if self.motor_due:
            for i, name in enumerate(self.names):
                self.actuator.rotor_rpm[name] = float(view[31+i])
                self.actuator.state[name] = float(view[37+i])
                self.actuator.force_cmd[name] = float(view[25+i])
        # Only the host query scene is refreshed. No CPU force evaluation or step.
        self.mj.mj_fwdPosition(model, data)
        self.mj.mj_fwdVelocity(model, data)
        if journal is not None:
            journal.mirror = time.perf_counter() - started
        if p.steps == 4 or p.steps % 20000 == 0:
            print(f"[physics] CUDA tick={p.steps} graphs={len(p.graphs)} command_bytes={self.upload_bytes} "
                  f"mirror_bytes={p.steps*p.view.nbytes} stream_wait_s={self.sync_s:.6f}", flush=True)
