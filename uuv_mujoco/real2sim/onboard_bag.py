"""Convert only DFKI onboard channels to ROS 2 and read matching evaluation bags."""
from pathlib import Path
import argparse
import hashlib
import json
import numpy as np
from scipy.spatial.transform import Rotation

CHANNELS = {
    "rc-out": ("/mavros/rc/out", "mavros_msgs/msg/RCOut"),
    "pressure2": ("/mavros/imu/static_pressure", "sensor_msgs/msg/FluidPressure"),
    "attitude": ("/mavros/imu/data", "sensor_msgs/msg/Imu"),
    "battery": ("/mavros/battery", "sensor_msgs/msg/BatteryState"),
}
RESERVED = frozenset(("random", "circle", "5m", "10m", "15m"))
EVALUATION = ("7m", "12m", "14m", "serpentine")


def _store():
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    store = get_typestore(Stores.ROS2_JAZZY)
    store.register(get_types_from_msg("std_msgs/Header header\nuint16[] channels\n", CHANNELS["rc-out"][1]))
    return store


def _message(types, key, row, ns):
    header = types["std_msgs/msg/Header"](types["builtin_interfaces/msg/Time"](*divmod(ns, 10**9)), "base_link")
    cls = types[CHANNELS[key][1]]
    if key == "rc-out":
        if np.any(row[1:] != np.rint(row[1:])) or np.any((row[1:] < 0) | (row[1:] > 65535)):
            raise ValueError("Bad PWM")
        return cls(header, row[1:].astype(np.uint16))
    if key == "pressure2":
        return cls(header, float(row[2]), 0.)
    if key == "battery":
        return cls(header, float(row[2]), *([float("nan")]*6), 0, 0, 0, True,
                   np.empty(0, np.float32), np.empty(0, np.float32), "", "")
    # ArduSub NED/FRD to ROS ENU/FLU. No accelerometer in this source.
    q = Rotation.from_euler("xyz", [row[1], -row[2], np.pi/2-row[3]]).as_quat()
    vector = types["geometry_msgs/msg/Vector3"]
    return cls(header, types["geometry_msgs/msg/Quaternion"](*q), np.zeros(9),
               vector(row[4], -row[5], -row[6]), np.zeros(9), vector(0., 0., 0.),
               np.array([-1.] + [0.]*8))


def convert_trial(src, dest):
    """Write a derived bag, retaining source hashes and relative clock offsets."""
    from rosbags.rosbag2 import Writer
    store = _store()
    events, hashes = [], {}
    for key in CHANNELS:
        source = src/(key+".csv")
        hashes[key] = hashlib.sha256(source.read_bytes()).hexdigest()
        rows = np.loadtxt(source, delimiter=",", skiprows=1, ndmin=2)
        if not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0]) <= 0):
            raise ValueError(f"Invalid source {source}")
        events.extend((r[0], key, r) for r in rows)
    events.sort(key=lambda event: event[0])
    origin = float(events[0][0])
    with Writer(dest, version=9) as writer:
        conn = {k: writer.add_connection(*pair, typestore=store) for k, pair in CHANNELS.items()}
        for t, k, row in events:
            ns = round((t-origin)*1e9)
            msg = _message(store.types, k, row, ns)
            writer.write(conn[k], ns, store.serialize_cdr(msg, msg.__msgtype__))
    (dest/"source.json").write_text(json.dumps(dict(trial=src.name, derived=True,
        time_origin_s=origin, source_sha256=hashes), indent=2))


def read_trial(path):
    """Reject ambiguous channels, stale data, and non-BlueROV2 PWM layouts."""
    from rosbags.highlevel import AnyReader
    streams = {k: [] for k in CHANNELS}
    with AnyReader([path], default_typestore=_store()) as reader:
        for key, pair in CHANNELS.items():
            conns = [c for c in reader.connections if (c.topic, c.msgtype) == pair]
            if len(conns) != 1:
                raise ValueError(f"Need exactly one {pair} in {path}")
            for c, ns, raw in reader.messages(connections=conns):
                m = reader.deserialize(raw, c.msgtype)
                if key == "rc-out":
                    if len(m.channels) < 6:
                        raise ValueError("Six PWM outputs required")
                    vals = m.channels[:6]
                elif key == "pressure2":
                    vals = [m.fluid_pressure]
                elif key == "battery":
                    vals = [m.voltage]
                else:
                    if m.orientation_covariance[0] < 0 or m.angular_velocity_covariance[0] < 0:
                        raise ValueError("Missing onboard attitude/rate")
                    q, w = m.orientation, m.angular_velocity
                    vals = [*Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz"), w.x, w.y, w.z]
                streams[key].append([ns*1e-9, *vals])
            arr = streams[key] = np.asarray(streams[key], float)
            if len(arr) < 2 or not np.isfinite(arr).all() or not np.all((np.diff(arr[:,0]) > 0) & (np.diff(arr[:,0]) <= .25)):
                raise ValueError(f"Empty, invalid or gapped {key}")
    if (np.any((streams["rc-out"][:, 1:] < 1000) | (streams["rc-out"][:, 1:] > 2000))
            or np.any((streams["battery"][:, 1] < 10) | (streams["battery"][:, 1] > 20))):
        raise ValueError("Check actual PWM and supply voltage units")
    return streams


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    for name in EVALUATION:
        convert_trial(args.raw/name, args.out/name)
        print(name, {k: len(v) for k, v in read_trial(args.out/name).items()})
