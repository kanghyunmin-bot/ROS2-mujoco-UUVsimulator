"""Create a small, explicitly synthetic vehicle import for testing offline workflows."""
import argparse
import json
from pathlib import Path
import shutil

import numpy as np
import trimesh
from rosbags.rosbag2 import StoragePlugin, Writer

from tools.vehicle_inputs import cal
from onboard_bag import CHANNELS, _message, _store


def recording(folder, phase, storage, vectored=False):
    store = _store()
    types = store.types
    topics = {**CHANNELS, "velocity": ("/body_velocity", "geometry_msgs/msg/TwistStamped")}
    with Writer(folder, version=9, storage_plugin=storage) as bag:
        connections = {k: bag.add_connection(*pair, typestore=store) for k, pair in topics.items()}
        for i in range(121):
            t = i * .1
            ns = i * 100_000_000
            x = t + phase
            header = types["std_msgs/msg/Header"](types["builtin_interfaces/msg/Time"](*divmod(ns, 10**9)), "base_link")
            vector = types["geometry_msgs/msg/Vector3"]
            velocity = vector(.16 * np.sin(x), .02 * np.cos(x), -.06 * np.cos(.6*x))
            twist = types["geometry_msgs/msg/Twist"](velocity, vector(0., 0., 0.))
            left, right, lift = np.cos(x), np.cos(x + .35), np.sin(.6*x)
            axes = [-right, -left, right, left, -lift, -lift] if vectored else [left, right, lift]
            data = {
                "velocity": types[topics["velocity"][1]](header, twist),
                "rc-out": _message(types, "rc-out", np.r_[t, 1500 + np.rint(90 * np.array(axes))], ns),
                "pressure2": _message(types, "pressure2", [t, t, 101325 + 9806.65 * (2 + .1*np.sin(.6*x))], ns),
                "attitude": _message(types, "attitude", [t, 0., 0., .07*np.sin(x), 0., 0., .07*np.cos(x)], ns),
                "battery": _message(types, "battery", [t, t, 15.9 - .01*t], ns),
            }
            for key, msg in data.items():
                bag.write(connections[key], ns, store.serialize_cdr(msg, msg.__msgtype__))


def create(root, *, vectored=False):
    root.mkdir(parents=True, exist_ok=False)
    for name in ("model", "config", "bags"):
        (root / name).mkdir()
    hull = trimesh.creation.icosphere(subdivisions=2)
    hull.apply_scale([250, 150, 100])
    hull.export(root / "model/hull.stl")
    profile = {"buoyancy_model": "ellipsoid", "half_height": .1, "cob_z_offset": .02,
               "thruster_response_model": "rpm", "linear_damping_linear": [3, 4, 5]}
    (root / "config/profiles.json").write_text(json.dumps({"nominal": profile}, indent=2) + "\n")
    shutil.copyfile(cal.RUNTIME / "config/thruster_performance.json", root / "config/thrusters.json")
    thrusters = [
        dict(name=name, kind=kind, pos_m=pos, direction=direction, pwm_sign=1, forward_sign=1, spin_sign=spin)
        for name, kind, pos, direction, spin in [
            ("port", "horizontal", [-.12, .13, 0], [1, 0, 0], 1),
            ("starboard", "horizontal", [-.12, -.13, 0], [1, 0, 0], -1),
            ("lift", "vertical", [0, 0, .06], [0, 0, 1], 1),
        ]
    ]
    spec = dict(version=1, name="Synthetic-ROV", frame="FLU", model="model/hull.stl", scale_m=.001,
                synthetic=True, body=dict(mass_kg=15., com_m=[0, 0, 0], inertia_kg_m2=[.1, .22, .26]),
                sensors={key: dict(pos_m=[0, 0, 0], quat_wxyz=[1, 0, 0, 0]) for key in ("imu", "pressure")},
                water=dict(surface_pressure_pa=101325, density_kg_m3=1000, gravity_m_s2=9.80665),
                profile_file="config/profiles.json", base_profile="nominal", thruster_perf_file="config/thrusters.json",
                thrusters=thrusters, velocity_frame="body_flu", train=["pulse"], holdout=["turn"])
    if vectored:
        # Body FLU, in the channel order expected by the simulated VECTORED mixer.
        a = 2**-.5
        spec["name"] = "Synthetic-Vectored"
        spec["sensors"]["dvl"] = dict(pos_m=[0, 0, 0], quat_wxyz=[0, 1, 0, 0])
        spec["thrusters"] = [
            dict(name=name, kind="horizontal" if direction[2] == 0 else "vertical",
                 pos_m=pos, direction=direction, pwm_sign=1, forward_sign=1, spin_sign=spin)
            for name, pos, direction, spin in [
                ("FR", [.2, -.12, 0], [-a, -a, 0], 1),
                ("FL", [.2, .12, 0], [-a, a, 0], -1),
                ("RR", [-.2, -.12, 0], [a, -a, 0], -1),
                ("RL", [-.2, .12, 0], [a, a, 0], 1),
                ("VR", [0, -.1, 0], [0, 0, -1], 1),
                ("VL", [0, .1, 0], [0, 0, -1], -1),
            ]
        ]
    (root / "import.json").write_text(json.dumps(spec, indent=2) + "\n")
    recording(root / "bags/pulse", 0., StoragePlugin.SQLITE3, vectored)
    recording(root / "bags/turn", 1., StoragePlugin.MCAP, vectored)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--vectored", action="store_true", help="Create a six-motor example for local ArduSub SITL")
    args = parser.parse_args()
    create(args.output, vectored=args.vectored)
    print(f"Synthetic inputs only. Inspect with python -m tools.vehicle_lab inspect {args.output}")
