"""Measure serialized vs pipelined pinned readback for an offline CUDA vehicle.

Each one-step graph produces all 59 float32 state and mounted-sensor values.
Control is a seeded open-loop device sequence, never a live controller.
"""
from __future__ import annotations

import argparse
from contextlib import redirect_stdout
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import warp as wp

from tools.vehicle_worlds import BatchRunner, NewtonCudaPlant, ROOT, load_plant, runtime_options
from physics.newton_cuda_step import _pack_mirror


def validate(samples, warmup):
    if (samples.ndim != 2 or samples.shape[1] != 59 or not len(samples)
            or not np.isfinite(samples).all() or samples[:, 45].any()
            or not np.array_equal(samples[:, 44], np.arange(1, len(samples)+1) + warmup)):
        raise ValueError("Nonfinite, missing, repeated or overflowed device sample")
    return hashlib.sha256(samples.tobytes()).hexdigest()


class _Runner(BatchRunner):
    def __init__(self, plant, slots):
        super().__init__(plant, [731])
        self.buffers = [wp.empty(59, dtype=float, device=plant.device) for _ in range(slots)]

    def _enqueue(self, index):
        super()._enqueue(index)
        p = self.plant
        d = p.data
        out = self.buffers[index % len(self.buffers)]
        wp.launch(_pack_mirror, 7, device=p.device,
                  inputs=[d.qpos, d.qvel, d.qacc, p.states[index].body_f, p.control.mujoco.ctrl,
                          p.motors.rpm, p.motors.drive, p.hull.fractions, p.ticks, p.errors, d.nacon, out])
        p.mounts.launch(d, out)


def _trial(slots, steps, warmup, path):
    _, initial, _, setup, _, _ = load_plant([
        "--engine", "mujoco", "--headless", "--profile", "bluerov2_cfd", "--thruster-loop-hz", "100",
        *runtime_options("cycle")])
    scene = ROOT / "uuv_mujoco/scenes/bluerov2_research_pool_scene.xml"
    plant = NewtonCudaPlant(initial.model, scene, setup.physics, mounts=True, mirror=False)
    run = _Runner(plant, slots)
    device = plant.device
    run.warmup()
    if not device.is_cuda or plant.dt != .0005 or plant.ticks.numpy()[0] != 0:
        raise ValueError("Expected a fresh 2 kHz CUDA plant")
    compute = wp.get_stream(device)
    copy = wp.Stream(device)
    pinned = [wp.empty(59, dtype=float, device="cpu", pinned=True) for _ in run.buffers]
    views = [x.numpy() for x in pinned]
    ready = [wp.Event(device=device) for _ in pinned]
    done = [wp.Event(device=device) for _ in pinned]
    first = wp.Event(device=device, enable_timing=True)
    last = wp.Event(device=device, enable_timing=True)

    def sample(count, timed):
        record = np.empty((count, 59), dtype=np.float32)
        submitted = np.empty(count, dtype=np.int64)
        age = np.empty(count, dtype=np.int64)
        if plant.current != 0:
            raise ValueError("Expected an even start tick")
        if timed:
            compute.record_event(first)
        start = time.perf_counter_ns()

        def consume(j):
            slot = j % slots
            wp.synchronize_event(done[slot])
            record[j] = views[slot]
            age[j] = time.perf_counter_ns() - submitted[j]

        for i in range(count):
            slot = i % slots
            if i >= slots:
                consume(i - slots)
            submitted[i] = time.perf_counter_ns()
            run.advance()
            compute.record_event(ready[slot])
            copy.wait_event(ready[slot])
            wp.copy(pinned[slot], run.buffers[slot], stream=copy)
            copy.record_event(done[slot])
        if timed:
            copy.record_event(last)
        for j in range(max(0, count - slots), count):
            consume(j)
        if timed:
            wp.synchronize_event(last)
        return record, age / 1.e6, (time.perf_counter_ns() - start) * 1.e-9

    validate(sample(warmup, False)[0], 0)
    data, age, wall = sample(steps, True)
    checksum = validate(data, warmup)
    if plant.motors.invalid.numpy().any() or not np.any(np.ptp(data[:, 25:31], axis=0)):
        raise ValueError("Invalid or static motor commands")
    np.savez(path, samples=data, submit_to_consumption_ms=age)
    return dict(slots=slots, gpu=device.name, steps=steps, warmup=warmup, wall_s=wall,
                device_span_ms=float(wp.get_event_elapsed_time(first, last)),
                steps_per_s=steps/wall, host_consumption_p99_ms=float(np.percentile(age, 99)),
                sha256=checksum)


def run_study(output, steps, warmup):
    if steps < 100 or warmup < 2 or warmup % 2 or steps + warmup >= 2**24:
        raise ValueError("Need even warmup, changing commands and exactly representable tick indices")
    output.mkdir(parents=True, exist_ok=False)
    trials = []
    for i, slots in enumerate((1, 2, 2, 1, 1, 2)):
        with (output / f"trial-{i}.log").open("x") as log, redirect_stdout(log):
            row = _trial(slots, steps, warmup, output / f"trial-{i}.npz")
        trials.append(row)
        print(row, flush=True)
        if row["sha256"] != trials[0]["sha256"]:
            raise ValueError("Different state or mounted sensor samples")
    result = dict(created_utc=datetime.now(timezone.utc).isoformat(),
                  commit=subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip(),
                  trials=trials, profile="bluerov2_cfd", seed=731, step_s=.0005, readback_bytes_per_tick=236,
                  scope="One-step graph, 100 Hz device commands, asynchronous copy stream and host consumption. "
                        "No SITL, network, sensor noise, feedback or wall pacing.")
    (output / "results.json").write_text(json.dumps(result, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--steps", type=int, default=10000)
    parser.add_argument("--warmup", type=int, default=1000)
    args = parser.parse_args()
    run_study(args.output, args.steps, args.warmup)
