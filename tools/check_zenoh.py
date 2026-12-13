"""Read actual Zenoh packets on a separate local peer and check the wire contract."""
import argparse
import json
import time
from collections import defaultdict
import zenoh

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--port", type=int, default=7448)
parser.add_argument("--seconds", type=float, default=6)
args = parser.parse_args()
cfg = zenoh.Config()
cfg.insert_json5("mode", '"client"')
cfg.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{args.port}"]))
cfg.insert_json5("scouting/multicast/enabled", "false")
records = defaultdict(list)


def _receive(sample):
    name = str(sample.key_expr).rsplit("/", 1)[-1]
    records[name].append(json.loads(sample.payload.to_bytes()))


with zenoh.open(cfg) as session:
    with session.declare_subscriber("uuv/bluerov2/*", _receive):
        time.sleep(args.seconds)
keys = dict(imu={"gyro_rad_s", "accel_m_s2"}, bar30={"pressure_pa"},
            dvl={"velocity_frd_m_s", "altitude_m", "valid"}, ping360={"angle_grad", "profile"})
for k, fields in keys.items():
    data = records[k]
    print(k, len(data), str(data[:1])[:200], flush=True)
    if len(data) < 2:
        raise RuntimeError(f"{k} has insufficient data")
    fields |= {"capture_s", "seq"}
    if k != "ping360":
        fields.add("arrival_s")
    for d in data:
        if set(d) != fields or d.get("arrival_s", d["capture_s"]) < d["capture_s"]:
            raise RuntimeError(f"Invalid {k} envelope")
        json.dumps(d, allow_nan=False)
    if any(a["seq"]+1 != b["seq"] or a["capture_s"] >= b["capture_s"] for a, b in zip(data, data[1:])):
        raise RuntimeError(f"Drop, duplicate or reordering in {k}")
locks = [x for x in records["dvl"] if x["valid"]]
print("A50 valid", len(locks), "Ping360 directions", len({x["angle_grad"] for x in records["ping360"]}))
if not locks or not any(max(x["profile"]) > 0 for x in records["ping360"]):
    raise RuntimeError("No measured bottom lock or no sonar profile")
