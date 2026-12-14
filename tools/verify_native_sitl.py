"""Exercise bidirectional Zenoh on a private, disarmed local ArduSub instance."""

import argparse
import json
import os
import signal
import subprocess
import time
from queue import Queue, Empty

from tools.check_zenoh import PREFIX, client, collect
from uuv_mujoco.physics.engines import DEFAULT_ENGINE, ENGINES
from uuv_mujoco.sitl import simulation


def wait_for(queue, predicate, timeout=4.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            row = queue.get(timeout=max(.001, deadline-time.monotonic()))
        except Empty:
            break
        if predicate(row):
            return row
    raise TimeoutError("Missing expected Zenoh response")


def verify(session, sub):
    status, replies = Queue(), Queue()

    def receiver(queue):
        return lambda sample: queue.put(json.loads(sample.payload.to_bytes()))

    with session.declare_subscriber(PREFIX+"vehicle", receiver(status)), \
            session.declare_subscriber(PREFIX+"ack/ping360", receiver(replies)):
        initial = wait_for(status, lambda p: p["connected"] and p["manual_enabled"])
        if initial["armed"] is not False or sub.read("HEARTBEAT")["base_mode"] & 128:
            raise RuntimeError("Check requires an unarmed SITL")
        cmd = dict(seq=1, x=0., y=0., z=.5, r=0., monotonic_s=time.monotonic())
        session.put(PREFIX+"cmd/manual", json.dumps(cmd).encode())
        wait_for(status, lambda p: p["last_manual_seq"] == 1 and p["manual_active"])
        wait_for(status, lambda p: p["last_manual_seq"] == 1 and not p["manual_active"])
        session.put(PREFIX+"cmd/manual", json.dumps(cmd).encode())
        wait_for(status, lambda p: p["rejected"] > initial["rejected"] and not p["manual_active"])
        print("Manual neutral submitted, expired and replay rejected", flush=True)
        for i, settings, expected in [(1, {"num_steps": 2}, True), (1, {"num_steps": 1}, False),
                                      (2, {"gain_setting": 15}, False), (3, {"num_steps": 1}, True)]:
            session.put(PREFIX+"config/ping360", json.dumps(dict(seq=i, **settings)).encode())
            reply = wait_for(replies, lambda p: p["request_seq"] == i)
            if reply["ok"] is not expected or (expected and reply["num_steps"] != settings["num_steps"]):
                raise RuntimeError(f"Unexpected config response {reply}")
            print("Ping360 response", reply, flush=True)


def check_adapter():
    """Exercise an optional ROS subscriber and stop the adapter before the native check."""
    env = dict(os.environ, ROS_DOMAIN_ID="187")
    sidecar = subprocess.Popen(["bash", "ros2/zenoh_adapter.bash", "--zenoh-port", "7548"], env=env)
    try:
        time.sleep(2)
        if sidecar.poll() is not None:
            raise RuntimeError("ROS adapter failed to start")
        subprocess.run(["bash", "-ec", 'source ros2/env.bash && "$env_dir/bin/python" tools/check_ros_adapter.py'],
                       timeout=22, env=env, check=True)
    finally:
        if sidecar.poll() is None:
            sidecar.send_signal(signal.SIGINT)
            try:
                sidecar.wait(timeout=8)
            except subprocess.TimeoutExpired:
                sidecar.terminate()
                sidecar.wait(timeout=4)
    if sidecar.returncode:
        raise RuntimeError(f"ROS adapter exited with status {sidecar.returncode}")
    print("ROS adapter stopped, checking native continuity", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10.)
    parser.add_argument("--with-ros2", action="store_true", help="Also check eight ROS topics on domain 187")
    parser.add_argument("--engine", choices=ENGINES, default=DEFAULT_ENGINE)
    args = parser.parse_args()
    flags = ["--headless", "--engine", args.engine, "--vehicle", "bluerov2_standard",
             "--profile", "bluerov2_cfd", "--zenoh", "--zenoh-port", "7548",
             "--sitl-instance", "73", "--zenoh-manual"]
    with simulation(os.environ["ARDUPILOT_ROOT"], sdk_port=14640, sim_port=9102,
                    sim_args=flags) as (sub, sim), client(7548) as session:
        sub.check_link()
        verify(session, sub)
        if args.with_ros2:
            check_adapter()
        records = collect(session, args.seconds, vehicle=True)
        if sim.poll() is not None or any(p["armed"] for p in records["vehicle"]):
            raise RuntimeError("Simulator exited or SITL armed during the check")
        print("Managed SITL verification passed", flush=True)


if __name__ == "__main__":
    main()
