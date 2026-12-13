"""Measure actual BlueROV2 ROS callbacks on one host, using a separate subscriber."""

import argparse
import csv
import json
import multiprocessing as mp
import os
from pathlib import Path
import sys
import time
from unittest.mock import patch

import numpy as np

IMU = "/imu/data"
IMAGE = "/stereo/left/image_raw"


def stamp(msg):
    t = msg.header.stamp
    return t.sec * 10**9 + t.nanosec


def receive(images, ready, stop, result):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import get_rmw_implementation_identifier
    from sensor_msgs.msg import Image, Imu

    records = []

    def record(topic, msg):
        now = time.monotonic_ns()
        records.append((topic, stamp(msg), now))

    rclpy.init(args=[])
    try:
        node = rclpy.create_node("uuv_local_latency_probe")
        node.create_subscription(Imu, IMU, lambda m: record(IMU, m), 10)
        if images:
            node.create_subscription(Image, IMAGE, lambda m: record(IMAGE, m), qos_profile_sensor_data)
        ready.set()
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
        result.put((get_rmw_implementation_identifier(), records))
        node.destroy_node()
    finally:
        rclpy.try_shutdown()


def measure(images, steps):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "uuv_mujoco"))
    import run_uuv_mujoco as runner
    from rclpy.publisher import Publisher
    from rclpy.utilities import get_rmw_implementation_identifier

    ctx = mp.get_context("spawn")
    ready, stop, result = ctx.Event(), ctx.Event(), ctx.Queue()
    child = ctx.Process(target=receive, args=(images, ready, stop, result))
    sent, timing = [], {}
    topics = (IMU, IMAGE) if images else (IMU,)
    publish = Publisher.publish
    loop = runner.run_configured_simulation_loop

    def timed_publish(pub, msg):
        topic = pub.topic_name
        if topic in topics:
            sent.append((topic, stamp(msg), time.monotonic_ns()))
        return publish(pub, msg)

    def timed_loop(**kwargs):
        child.start()
        try:
            if not ready.wait(10):
                raise RuntimeError("ROS subscriber did not start")
            time.sleep(0.5)
            data = kwargs["initial_setup"].data
            start_sim = data.time
            timing["start"] = time.monotonic_ns()
            loop(**kwargs)
            timing["end"] = time.monotonic_ns()
            timing["sim_s"] = data.time - start_sim
            time.sleep(0.3)
            stop.set()
            rmw, received = result.get(timeout=5)
            if rmw != get_rmw_implementation_identifier() or rmw != os.environ["RMW_IMPLEMENTATION"]:
                raise RuntimeError("Middleware mismatch")
            timing["rmw"] = rmw
            timing["received"] = received
        finally:
            stop.set()
            child.join(timeout=2)
            if child.is_alive():
                child.terminate()
                child.join(timeout=2)

    args = ["run_uuv_mujoco.py", "--ros2", "--headless", "--steps", str(steps),
            "--ros2-sensor-hz", "100", "--thruster-loop-hz", "100"]
    if images:
        args += ["--ros2-images", "--ros2-image-width", "640", "--ros2-image-height", "360",
                 "--ros2-image-hz", "15"]
    with patch.object(sys, "argv", args), patch.object(Publisher, "publish", timed_publish), \
            patch.object(runner, "run_configured_simulation_loop", timed_loop):
        runner.main()
    return topics, sent, timing


def report(path, topics, sent, timing):
    start, end = timing["start"], timing["end"]
    elapsed = (end - start) / 1e9
    cutoff = start + 1_000_000_000
    received = {(topic, key): at for topic, key, at in timing["received"]}
    summary = dict(rmw=timing["rmw"], wall_s=elapsed, sim_s=timing["sim_s"],
                   rtf=timing["sim_s"] / elapsed)
    if len(received) != len(timing["received"]) or len({(t, k) for t, k, _ in sent}) != len(sent):
        raise RuntimeError("Repeated ROS stamp, cannot match deliveries unambiguously")
    with path.with_suffix(".csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["topic", "stamp_ns", "send_ns", "callback_ns", "latency_ms"])
        for topic in topics:
            durations = []
            count = 0
            for name, key, at in sent:
                if name != topic or not cutoff <= at < end:
                    continue
                count += 1
                callback = received.get((topic, key))
                ms = None if callback is None else (callback - at) / 1e6
                writer.writerow([topic, key, at, callback, ms])
                if ms is not None:
                    durations.append(ms)
            if not durations or min(durations) < 0:
                raise RuntimeError(f"Missing or invalid delivery timestamps for {topic}")
            summary[topic] = dict(sent=count, received=len(durations), hz=count / (elapsed - 1),
                                  p50_p95_p99_ms=np.percentile(durations, [50, 95, 99]).tolist())
    path.with_suffix(".json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="output stem for CSV and JSON")
    parser.add_argument("--images", action="store_true")
    parser.add_argument("--steps", type=int, default=14000)
    opts = parser.parse_args()
    opts.output.parent.mkdir(parents=True, exist_ok=True)
    report(opts.output, *measure(opts.images, opts.steps))
