"""Run independent CUDA UUV worlds without SITL or sensors."""
from __future__ import annotations

import argparse
from contextlib import redirect_stdout
import csv
from datetime import datetime, timezone
from importlib.metadata import version
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import warp as wp

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "uuv_mujoco"))
from physics.newton_cuda_step import NewtonCudaPlant  # noqa: E402
from tools.vehicle_trial import load_plant, runtime_options, scene_digest  # noqa: E402


@wp.kernel
def _commands(ticks: wp.array(dtype=int), seeds: wp.array(dtype=int),
              targets: wp.array2d(dtype=float), motor_dt: wp.array(dtype=float)):
    world = wp.tid()
    if ticks[world] % 20 == 0:
        rng = wp.rand_init(seeds[world], ticks[world] // 20)
        for motor in range(targets.shape[1]):
            targets[world, motor] = wp.randf(rng, -0.35, 0.35)
        motor_dt[world] = 0.01


@wp.kernel
def _reset_motor(world: int, targets: wp.array2d(dtype=float), motor_dt: wp.array(dtype=float),
                 rpm: wp.array2d(dtype=float), drive: wp.array2d(dtype=float),
                 amps: wp.array2d(dtype=float), power: wp.array2d(dtype=float), force: wp.array2d(dtype=float),
                 invalid: wp.array2d(dtype=int), ctrl: wp.array(dtype=float), reaction: wp.array(dtype=wp.vec3),
                 ticks: wp.array(dtype=int), errors: wp.array(dtype=int)):
    i = wp.tid()
    if i < targets.shape[1]:
        targets[world, i] = 0.
        rpm[world, i] = 0.
        drive[world, i] = 0.
        amps[world, i] = 0.
        power[world, i] = 0.
        force[world, i] = 0.
        invalid[world, i] = 0
        ctrl[world * targets.shape[1] + i] = 0.
    if i == 0:
        motor_dt[world] = -1.
        ticks[world] = 0
        errors[world] = 0
        reaction[world] = wp.vec3()


def seeded_inputs(worlds, steps, seed):
    """Generate commands on Warp CPU with the GPU batch's RNG and tick contract."""
    rng = np.random.default_rng(seed)
    seeds = rng.integers(1, 2**31 - 1, size=worlds, dtype=np.int32)
    ticks = wp.zeros(worlds, dtype=int, device="cpu")
    seed_array = wp.array(seeds, dtype=int, device="cpu")
    targets = wp.zeros((worlds, 6), dtype=float, device="cpu")
    motor_dt = wp.full(worlds, value=-1., dtype=float, device="cpu")
    commands = []
    for tick in range(0, steps, 20):
        ticks.assign(np.full(worlds, tick, np.int32))
        wp.launch(_commands, worlds, device="cpu", inputs=[ticks, seed_array, targets, motor_dt])
        commands.append(targets.numpy().copy())
    return seeds, np.asarray(commands, dtype=np.float32)


PROFILES = ("bluerov2_cfd", "bluerov2_cad")


def input_identity(profile, commands):
    if profile not in PROFILES:
        raise ValueError("Expected a Standard batch profile")
    config = ROOT / "uuv_mujoco/config/sim_profiles_bluerov2.json"
    spec = json.loads(config.read_text())[profile]
    return dict(command_sha256=sha256(commands.astype("<f4", copy=False).tobytes()).hexdigest(),
                scene_sha256=scene_digest(spec), profile_sha256=sha256(config.read_bytes()).hexdigest())


@wp.kernel
def _schedule(ticks: wp.array(dtype=int), table: wp.array3d(dtype=float),
              targets: wp.array2d(dtype=float), motor_dt: wp.array(dtype=float)):
    world = wp.tid()
    if ticks[world] % 20 == 0:
        for j in range(targets.shape[1]):
            targets[world, j] = table[ticks[world] // 20, world, j]
        motor_dt[world] = 0.01


@wp.kernel
def _contacts(count: wp.array(dtype=int), world_ids: wp.array(dtype=int), totals: wp.array(dtype=int)):
    i = wp.tid()
    if i < count[0]:
        wp.atomic_add(totals, world_ids[i], 1)


class BatchRunner:
    """Commands and graph replay on one resident plant with independent worlds."""
    def __init__(self, plant, seeds, graph_steps=1, graph=True, commands=None):
        self.plant = plant
        self.graph_steps = graph_steps
        self.graph = graph
        if graph_steps not in (1, 2, 5):
            raise ValueError("Graph steps must be 1, 2 or 5")
        if len(seeds) != plant.worlds:
            raise ValueError("Expected one seed per world")
        self.seeds = wp.array(np.asarray(seeds, np.int32), dtype=int, device=plant.device)
        if commands is not None and (commands.ndim != 3 or commands.shape[1:] != (plant.worlds, 6)
                                     or not len(commands) or not np.isfinite(commands).all()):
            raise ValueError("Expected a finite schedule of six inputs per world")
        self.scheduled_ticks = 0
        self.table = None if commands is None else wp.array(commands, dtype=float, device=plant.device)
        self.contacts = wp.zeros(plant.worlds, dtype=int, device=plant.device) if commands is not None else None
        self.graphs = {}
        self.initial = None

    def _enqueue(self, index):
        p = self.plant
        if self.table is None:
            wp.launch(_commands, p.worlds, device=p.device, inputs=[p.ticks, self.seeds, p.targets, p.motor_dt])
        else:
            wp.launch(_schedule, p.worlds, device=p.device, inputs=[p.ticks, self.table, p.targets, p.motor_dt])
        p._enqueue(index)
        if self.contacts is not None:
            ids = p.data.contact.worldid
            wp.launch(_contacts, ids.shape[0], device=p.device, inputs=[p.data.nacon, ids, self.contacts])

    def warmup(self):
        """Warm two ticks, freeze their resulting initial state, then capture graphs."""
        p = self.plant
        for _ in range(2):
            p.advance(False)
        wp.synchronize_device(p.device)
        p.ticks.zero_()
        p.data.time.zero_()
        self.initial = {name: wp.clone(getattr(p.state, name)) for name in ("joint_q", "joint_qd", "body_q", "body_qd")}
        if self.graph:
            for initial in (0, 1):
                with wp.ScopedCapture(device=p.device) as capture:
                    index = initial
                    for _ in range(self.graph_steps):
                        self._enqueue(index)
                        index = 1 - index
                self.graphs[initial] = capture.graph
        wp.synchronize_device(p.device)

    def advance(self, steps=None):
        p = self.plant
        steps = self.graph_steps if steps is None else steps
        if steps < 1 or steps > self.graph_steps:
            raise ValueError("Invalid block size")
        if self.table is not None:
            if self.scheduled_ticks + steps > self.table.shape[0] * 20:
                raise ValueError("Input table exhausted")
            self.scheduled_ticks += steps
        if self.graph and steps == self.graph_steps:
            wp.capture_launch(self.graphs[p.current])
            if steps % 2:
                p.current = 1 - p.current
            p.steps += steps
        else:
            for _ in range(steps):
                self._enqueue(p.current)
                p.current = 1 - p.current
                p.steps += 1

    def reset_world(self, world):
        """Reset one nonzero world to its warmed free-water initial condition."""
        import mujoco_warp as mjw

        p = self.plant
        if self.initial is None or not 0 < world < p.worlds:
            raise ValueError("Reset requires a warmed plant and a nonzero valid world")
        mask = np.zeros(p.worlds, dtype=bool)
        mask[world] = True
        mjw.reset_data(p.solver.mjw_model, p.data, reset=wp.array(mask, dtype=bool, device=p.device))
        for state in p.states:
            for name, source in self.initial.items():
                destination = getattr(state, name)
                stride = destination.shape[0] // p.worlds
                wp.copy(destination, source, dest_offset=world*stride, src_offset=world*stride, count=stride)
        m = p.motors
        wp.launch(_reset_motor, p.nu if hasattr(p, "nu") else p.targets.shape[1], device=p.device,
                  inputs=[world, p.targets, p.motor_dt, m.rpm, m.drive, m.amps, m.power, m.force,
                          m.invalid, p.control.mujoco.ctrl, m.reaction_world, p.ticks, p.errors])


def setup(worlds, seed, graph_steps=1, graph=True, profile=PROFILES[0], commands=None):
    """Create and warm the real CUDA plant and return its independent seeds."""
    if profile not in PROFILES:
        raise ValueError("Expected a Standard batch profile")
    _, initial, _, setup_result, _, _ = load_plant([
        "--engine", "mujoco", "--headless", "--profile", profile, "--thruster-loop-hz", "100",
        *runtime_options("cycle")])
    scene = ROOT / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    if profile == "bluerov2_cad":
        from sim.physics.blue_collision import resolve_cad_scene
        scene = resolve_cad_scene(scene)
    plant = NewtonCudaPlant(initial.model, scene, setup_result.physics, worlds=worlds, mirror=False)
    generator = np.random.default_rng(seed)
    seeds = generator.integers(1, 2**31-1, size=worlds, dtype=np.int32)
    runner = BatchRunner(plant, seeds, graph_steps, graph, commands)
    runner.warmup()
    return runner, seeds


def run(output, worlds, steps, seed=731, graph=True, graph_steps=1, reset_world=None, reset_step=None,
        current_spread=0., profile=PROFILES[0]):
    if (worlds < 1 or steps < 1 or graph_steps not in (1, 2, 5)
            or not np.isfinite(current_spread) or current_spread < 0.):
        raise ValueError("Invalid world count, step count or graph length")
    if (reset_world is None) != (reset_step is None):
        raise ValueError("Specify both reset world and reset step")
    if reset_world is not None and not (0 < reset_world < worlds and 0 < reset_step < steps):
        raise ValueError("Reset requires a nonzero world and an interior step")
    output.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    with (output / "setup.log").open("w") as log, redirect_stdout(log):
        commands = seeded_inputs(worlds, steps, seed)[1] if profile == "bluerov2_cad" else None
        identity = input_identity(profile, commands) if commands is not None else {}
        runner, seeds = setup(worlds, seed, graph_steps, graph, profile, commands)
    p = runner.plant
    baseline_current = p.hull.currents.numpy()
    rng = np.random.default_rng(seed)
    currents = baseline_current + rng.uniform(-current_spread, current_spread, (worlds, 3)).astype(np.float32)
    p.hull.currents.assign(currents)
    wp.synchronize_device(p.device)
    startup = time.perf_counter() - start
    pool_before = wp.get_mempool_used_mem_current(p.device)
    event_start = wp.Event(device=p.device, enable_timing=True)
    event_end = wp.Event(device=p.device, enable_timing=True)
    wp.record_event(event_start)
    wall_start = time.perf_counter()
    i = 0
    while i < steps:
        if reset_step == i:
            runner.reset_world(reset_world)
        block = min(graph_steps, steps - i)
        if reset_step is not None and i < reset_step < i + block:
            block = reset_step - i
        runner.advance(block)
        i += block
    wp.record_event(event_end)
    wp.synchronize_event(event_end)
    wall = time.perf_counter() - wall_start
    device_ms = float(wp.get_event_elapsed_time(event_start, event_end))
    pool_after = wp.get_mempool_used_mem_current(p.device)
    pool_high = wp.get_mempool_used_mem_high(p.device)
    ticks = p.ticks.numpy()
    error = p.errors.numpy()
    invalid = p.motors.invalid.numpy()
    poses = p.state.body_q.numpy()[p.ids]
    velocity = p.state.body_qd.numpy()[p.ids]
    rpm, forces, targets = p.motors.rpm.numpy(), p.motors.force.numpy(), p.targets.numpy()
    voltage = p.motors.voltage.numpy()
    contacts = None if runner.contacts is None else runner.contacts.numpy().tolist()
    inclusive = time.perf_counter() - wall_start
    expected = np.full(worlds, steps, dtype=int)
    if reset_world is not None:
        expected[reset_world] = steps - reset_step
    if (not np.array_equal(ticks, expected) or np.any(error) or np.any(invalid)
            or not all(np.isfinite(a).all() for a in (poses, velocity, rpm, forces, targets))):
        raise RuntimeError("Invalid simulation ticks, overflow, motor status or nonfinite state")
    with (output / "worlds.csv").open("w", newline="") as file:
        fields = ["world", "seed", "ticks", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
                  "vx_mps", "vy_mps", "vz_mps", "wx_rad_s", "wy_rad_s", "wz_rad_s",
                  "current_x_mps", "current_y_mps", "current_z_mps", "voltage_v"]
        fields += [f"rpm_{i}" for i in range(p.targets.shape[1])]
        fields += [f"force_{i}_n" for i in range(p.targets.shape[1])]
        fields += [f"target_{i}" for i in range(p.targets.shape[1])]
        writer = csv.writer(file)
        writer.writerow(fields)
        for world in range(worlds):
            writer.writerow([world, int(seeds[world]), int(ticks[world]), *poses[world],
                             *velocity[world], *currents[world], voltage[world],
                             *rpm[world], *forces[world], *targets[world]])
    git = lambda *args: subprocess.check_output(["git", "-C", str(ROOT), *args], text=True).strip()
    report = dict(created_utc=datetime.now(timezone.utc).isoformat(), commit=git("rev-parse", "HEAD"),
                  working_tree=git("status", "--short"), device=str(p.device), device_name=p.device.name,
                  versions={name: version(name) for name in ("mujoco", "newton", "warp-lang")},
                  solver="Newton SolverMuJoCo with MJWarp", profile=profile, worlds=worlds, steps=steps,
                  physics_dt_s=p.dt, motor_update_ticks=20, motor_dt_s=.01, seed=seed,
                  current_spread_mps=current_spread,
                  input="Per-world seeded random actuator-axis commands in [-0.35, 0.35] at 100 Hz",
                  cuda_graph=graph, graph_steps=graph_steps if graph else None, warmup_physics_steps=2,
                  startup_s=startup, wall_s=wall, cuda_event_ms=device_ms,
                  aggregate_vehicle_steps_s=worlds*steps/wall, batch_steps_s=steps/wall,
                  compute_rtf_per_world=steps*p.dt/wall,
                  warp_mempool_current_before_bytes=pool_before, warp_mempool_current_after_bytes=pool_after,
                  warp_mempool_process_high_bytes=pool_high, total_process_vram_peak_bytes=None,
                  reset_world=reset_world, reset_step=reset_step,
                  scope="Unpaced GPU physics, motor dynamics and periodic device commands. No SITL, sensor, rendering or policy readback.",
                  limits=["Independent worlds share no modeled vehicle-fluid interaction.",
                          "CUDA event time spans launches and possible device idle gaps; wall includes host dispatch.",
                          "Warp mempool high-water mark excludes non-pool allocations and is not total process VRAM.",
                          "Reset is supported only for nonzero worlds in the tested free-water scenario, not contact isolation.",
                          "No per-step latency distribution, CPU use, total VRAM peak or closed-loop result is measured."])
    if commands is not None:
        report.update(**identity, contact_points=contacts, wall_with_endpoints_s=inclusive,
                      vehicle_steps_with_endpoints_s=worlds*steps/inclusive,
                      input="Common precomputed float32 actuator schedule, resident before timed replay")
    (output / "result.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=PROFILES, default=PROFILES[0])
    parser.add_argument("--worlds", type=int, default=32)
    parser.add_argument("--steps", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=731)
    parser.add_argument("--no-cuda-graph", action="store_true")
    parser.add_argument("--graph-steps", type=int, choices=(1, 2, 5), default=1)
    parser.add_argument("--reset-world", type=int)
    parser.add_argument("--reset-step", type=int)
    parser.add_argument("--current-spread", type=float, default=0., help="Uniform per-axis current range [m/s]")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run(args.output, args.worlds, args.steps, args.seed, not args.no_cuda_graph,
                 args.graph_steps, args.reset_world, args.reset_step, args.current_spread, args.profile)
    print(json.dumps({"worlds": result["worlds"], "aggregate_vehicle_steps_s": result["aggregate_vehicle_steps_s"]}))


if __name__ == "__main__":
    main()
