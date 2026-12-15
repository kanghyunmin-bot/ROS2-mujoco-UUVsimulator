"""Inspect ROS 2 recordings and prepare measured trials for Real2Sim.

Recorded timestamps are relative to the earliest message in a bag. IMU poses
are ROS ENU/FLU and output poses use NED/FRD. Velocity must be measured at the
base origin and its frame must be declared explicitly.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from rosbags.highlevel import AnyReader

from onboard_bag import _store

ROLE_TYPES = {
    "rc-out": ("mavros_msgs/msg/RCOut",),
    "pressure2": ("sensor_msgs/msg/FluidPressure",),
    "attitude": ("sensor_msgs/msg/Imu",),
    "battery": ("sensor_msgs/msg/BatteryState",),
    "velocity": ("geometry_msgs/msg/TwistStamped", "geometry_msgs/msg/TwistWithCovarianceStamped"),
}


def inspect_bag(path: Path) -> dict:
    """List available topics and potential measurement roles."""
    path = Path(path).resolve()
    with AnyReader([path], default_typestore=_store()) as reader:
        topics = [{"topic": c.topic, "type": c.msgtype, "count": c.msgcount} for c in reader.connections]
    topics.sort(key=lambda c: (c["topic"], c["type"]))
    candidates = {role: [item["topic"] for item in topics if item["type"] in types]
                  for role, types in ROLE_TYPES.items()}
    return {"path": str(path), "topics": topics, "candidates": candidates,
            "missing": [role for role, values in candidates.items() if not values],
            "ambiguous": [role for role, values in candidates.items() if len(values) > 1]}


def _select_topics(reader, mapping):
    if not isinstance(mapping, dict) or set(mapping) - set(ROLE_TYPES):
        raise ValueError("mapping must contain known measurement roles and exact topic names")
    selected = {}
    for role, types in ROLE_TYPES.items():
        found = [c for c in reader.connections if c.msgtype in types and
                 (role not in mapping or c.topic == mapping[role])]
        if len(found) != 1:
            raise ValueError(f"{role}: expected one matching topic, found {len(found)}; provide an explicit mapping")
        selected[role] = found[0]
    return selected


def _values(role, message, motor_count, velocity_frame):
    if role == "rc-out":
        channels = np.asarray(message.channels, dtype=float)
        if len(channels) < motor_count:
            raise ValueError("RC_OUT has fewer channels than the vehicle")
        value = channels[:motor_count]
        if np.any((value < 1100) | (value > 1900) | (value != np.rint(value))):
            raise ValueError("RC_OUT PWM values must be integer microseconds from 1100 to 1900")
        return value
    if role == "pressure2":
        return [message.fluid_pressure]
    if role == "battery":
        if message.voltage <= 0:
            raise ValueError("Battery voltage must be positive")
        return [message.voltage]
    if role == "velocity":
        expected_frame = "base_link" if velocity_frame == "body_flu" else "base_link_frd"
        if message.header.frame_id != expected_frame:
            raise ValueError("Velocity must be measured at base_link origin; mount correction is not provided")
        twist = message.twist.twist if message.__msgtype__.endswith("TwistWithCovarianceStamped") else message.twist
        v = np.array([twist.linear.x, twist.linear.y, twist.linear.z], dtype=float)
        return v * ([1, -1, -1] if velocity_frame == "body_flu" else [1, 1, 1])
    if message.header.frame_id != "base_link":
        raise ValueError("IMU orientation and angular rate must be aligned with base_link")
    if message.orientation_covariance[0] < 0 or message.angular_velocity_covariance[0] < 0:
        raise ValueError("IMU orientation and angular velocity are required")
    q, w = message.orientation, message.angular_velocity
    quat = np.array([q.x, q.y, q.z, q.w], dtype=float)
    if not np.isclose(np.linalg.norm(quat), 1., atol=1.e-3):
        raise ValueError("IMU orientation quaternion must be normalized")
    world = Rotation.from_matrix([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
    body = Rotation.from_matrix([[1, 0, 0], [0, -1, 0], [0, 0, -1]])
    rpy = (world * Rotation.from_quat(quat) * body).as_euler("xyz")
    return [*rpy, w.x, -w.y, -w.z]


def _save_csv(path, data, names):
    np.savetxt(path, data, delimiter=",", header=",".join(names), comments="", fmt="%.12g")


def _hash_sources(path):
    files = [path] if path.is_file() else sorted(x for x in path.rglob("*") if x.is_file())
    hashes = {}
    for source in files:
        digest = hashlib.sha256()
        with source.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
        hashes[str(source.name if path.is_file() else source.relative_to(path))] = digest.hexdigest()
    return hashes


def import_trial(path: Path, output: Path, *, mapping=None, motor_count=6, surface_pressure_pa,
                 density_kg_m3, gravity_m_s2, velocity_frame, initial_depth_reference="pressure", max_gap_s=.25,
                 pressure_pos_m=None):
    """Write one aligned, physically specified recording for the package fitter."""
    path, output = Path(path).resolve(), Path(output).resolve()
    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    if path.is_dir() and output.is_relative_to(path):
        raise ValueError("Output must be outside the source bag")
    if not isinstance(motor_count, int) or isinstance(motor_count, bool) or motor_count < 1:
        raise ValueError("motor_count must be a positive integer")
    constants = np.asarray([surface_pressure_pa, density_kg_m3, gravity_m_s2, max_gap_s], dtype=float)
    if not np.isfinite(constants).all() or np.any(constants <= 0):
        raise ValueError("Pressure, density, gravity and max gap must be finite and positive")
    if velocity_frame not in {"body_flu", "body_frd"}:
        raise ValueError("velocity_frame must be body_flu or body_frd")
    if initial_depth_reference != "pressure":
        raise ValueError("The pressure-derived initial depth requires a pressure sensor reference")
    streams, timing = {}, {}
    with AnyReader([path], default_typestore=_store()) as reader:
        selected = _select_topics(reader, mapping or {})
        origin_ns = reader.start_time
        for role, connection in selected.items():
            times, values, offsets, stamps = [], [], [], []
            for conn, ns, raw in reader.messages(connections=[connection]):
                message = reader.deserialize(raw, conn.msgtype)
                stamp = message.header.stamp
                header_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
                stamps.append(header_ns)
                offsets.append((ns - header_ns) * 1.e-9)
                times.append((ns - origin_ns) * 1.e-9)
                values.append(_values(role, message, motor_count, velocity_frame))
            if len(times) < 2:
                raise ValueError(f"{role}: at least two messages are required")
            t, v = np.asarray(times, dtype=float), np.asarray(values, dtype=float)
            if (not np.isfinite(t).all() or not np.isfinite(v).all() or np.any(np.diff(t) <= 0)
                    or np.any(np.diff(t) > max_gap_s + 1.e-9)):
                raise ValueError(f"{role}: timestamps, values or maximum gap are invalid")
            # Preserve the receive timeline, but never silently mix clock domains.
            stamped = any(stamps)
            if stamped and (np.any(np.diff(stamps) <= 0) or max(map(abs, offsets)) > max_gap_s + 1e-9):
                raise ValueError(f"{role}: header time is unordered or too far from the bag clock")
            timing[role] = dict(header_present=stamped, min_offset_s=min(offsets) if stamped else None,
                                max_offset_s=max(offsets) if stamped else None)
            streams[role] = (t, v)
    start = max(t[0] for t, _ in streams.values())
    end = min(t[-1] for t, _ in streams.values())
    imu_t, imu = streams["attitude"]
    valid = (imu_t >= start) & (imu_t <= end)
    t = imu_t[valid]
    if len(t) < 2:
        raise ValueError("The streams have no common interval")
    angles = np.unwrap(imu[:, :3], axis=0)
    state = np.column_stack((angles, imu[:, 3:]))[valid]
    def interp(role):
        x, v = streams[role]
        return np.column_stack([np.interp(t, x, v[:, i]) for i in range(v.shape[1])])
    velocity = interp("velocity")
    pressure = interp("pressure2")[:, 0]
    depth = (pressure - surface_pressure_pa) / (density_kg_m3 * gravity_m_s2)
    if pressure_pos_m is not None:
        mount = np.asarray(pressure_pos_m, dtype=float)
        if mount.shape != (3,) or not np.isfinite(mount).all():
            raise ValueError("Invalid pressure sensor position in FLU")
        # Convert the mounting lever to FRD before rotating it into world NED.
        lever_down = Rotation.from_euler("xyz", state[:, :3]).apply(mount * [1, -1, -1])[:, 2]
        depth -= lever_down
        initial_depth_reference = "base_link"
    if depth[0] <= 0:
        raise ValueError("Initial pressure-derived depth must be positive")
    voltage = interp("battery")[:, 0]
    real = np.column_stack((t, velocity[:, 0], velocity[:, 1], depth,
                            np.rad2deg(state[:, :3]), velocity[:, 2], state[:, 3:]))
    pwm_t, pwm = streams["rc-out"]
    metadata = {"clock": "bag_receive", "header_timing": timing,
                "initial_depth_m": float(depth[0]), "initial_depth_reference": initial_depth_reference,
                "pressure_pos_m": pressure_pos_m,
                "source": str(path), "source_files_sha256": _hash_sources(path),
                "topics": {role: c.topic for role, c in selected.items()}, "origin_ns": int(origin_ns),
                "velocity_frame": velocity_frame, "surface_pressure_pa": float(surface_pressure_pa),
                "density_kg_m3": float(density_kg_m3), "gravity_m_s2": float(gravity_m_s2),
                "start_s": float(t[0]), "end_s": float(t[-1]), "max_gap_s": float(max_gap_s)}
    output.mkdir(parents=True, exist_ok=False)
    _save_csv(output / "real.csv", real, ["t_s", "surge_mps", "sway_mps", "depth_m", "roll_deg",
              "pitch_deg", "yaw_deg", "heave_mps", "roll_rate_radps", "pitch_rate_radps", "yaw_rate_radps"])
    _save_csv(output / "pwm.csv", np.column_stack((pwm_t, pwm)), ["t_s", *(f"pwm{i}" for i in range(1, motor_count+1))])
    _save_csv(output / "voltage.csv", np.column_stack((t - t[0], voltage)), ["sim_time", "voltage_v"])
    (output / "metadata.json").write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n")
    return metadata
