"""Read-only local Zenoh verification for the BlueROV2 pool scene."""

import argparse
from collections import defaultdict
from contextlib import contextmanager
import json
import math
import time

import zenoh


PREFIX = "uuv/bluerov2/"
SENSORS = {
    "imu": {"gyro_rad_s", "accel_m_s2", "arrival_s"},
    "bar30": {"pressure_pa", "arrival_s"},
    "dvl": {"velocity_frd_m_s", "altitude_m", "valid", "arrival_s"},
    "ping360": {"angle_grad", "profile"},
}


@contextmanager
def client(port):
    """Connect to the simulator without discovery or network listeners."""
    cfg = zenoh.Config()
    cfg.insert_json5("mode", '"client"')
    cfg.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{port}"]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    with zenoh.open(cfg) as session:
        yield session


def check(records, vehicle):
    """Validate received packets in one continuous run without a world reset."""
    keys = list(SENSORS) + ["clock", "battery"] + (["vehicle"] if vehicle else [])
    for k in keys:
        items = records[k]
        print(k, len(items), flush=True)
        if len(items) < (1 if k == "battery" else 2):
            raise RuntimeError(f"{k} has insufficient data")
        for p in items:
            json.dumps(p, allow_nan=False)
            if k in SENSORS:
                if (set(p) != SENSORS[k] | {"capture_s", "seq"}
                        or p.get("arrival_s", p["capture_s"]) < p["capture_s"]):
                    raise RuntimeError(f"Invalid {k} envelope")
            elif k == "vehicle":
                if not p["connected"] or p["armed"] is None or p["custom_mode"] is None:
                    raise RuntimeError("Missing ArduSub status")
            elif k == "battery":
                if not p["valid"] or p["source"] != "t200_curve_estimate":
                    raise RuntimeError(f"Battery estimate unavailable: {p}")
                if not math.isclose(p["current_a"] * p["voltage_v"], p["power_w"]):
                    raise RuntimeError("Battery power is inconsistent")
        stamp = "capture_s" if k in SENSORS else "monotonic_s" if k == "vehicle" else "sim_ns"
        if any(a["seq"]+1 != b["seq"] or a[stamp] >= b[stamp] for a, b in zip(items, items[1:])):
            raise RuntimeError(f"Drop, duplicate, rewind or reordering in {k}")
    clocks = records["clock"]
    stamps = {(p["epoch"], p["sim_ns"]) for p in clocks}
    for p in records["battery"]:
        if clocks[0]["sim_ns"] <= p["sim_ns"] <= clocks[-1]["sim_ns"]:
            if (p["epoch"], p["sim_ns"]) not in stamps:
                raise RuntimeError("Battery timestamp does not match simulation clock")
    locks = sum(x["valid"] for x in records["dvl"])
    directions = len({x["angle_grad"] for x in records["ping360"]})
    print("A50 valid", locks, "Ping360 directions", directions)
    if not locks or not any(max(x["profile"]) > 0 for x in records["ping360"]):
        raise RuntimeError("No measured bottom lock or no sonar profile")
    print("battery", records["battery"][-1])
    if vehicle:
        print("vehicle", records["vehicle"][-1])


def collect(session, seconds, vehicle):
    """Read a finite interval on a separate Zenoh client."""
    records = defaultdict(list)
    errors = []

    def receive(sample):
        try:
            records[str(sample.key_expr).removeprefix(PREFIX)].append(json.loads(sample.payload.to_bytes()))
        except ValueError as exc:
            errors.append(str(exc))

    with session.declare_subscriber(PREFIX+"*", receive):
        time.sleep(seconds)
    if errors:
        raise RuntimeError(errors[0])
    check(records, vehicle)
    return records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=7448)
    parser.add_argument("--seconds", type=float, default=6.)
    parser.add_argument("--vehicle", action="store_true", help="Require a managed ArduSub heartbeat")
    args = parser.parse_args()
    with client(args.port) as link:
        collect(link, args.seconds, args.vehicle)
