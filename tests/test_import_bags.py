"""Test measured ROS 2 bag import with genuine serialized messages."""
import json
import os
from pathlib import Path

import numpy as np
import pytest
from rosbags.rosbag2 import StoragePlugin, Writer

from import_bags import import_trial, inspect_bag
from onboard_bag import _message, _store, read_trial
from real2sim_auto import validate_trial


def make_bag(path, *, mcap=False, velocity=True, motors=6, variant=0, duplicate=False,
             frame="base_link", velocity_id=None, header_delay=0, rolling=False):
    """Create a reusable five-second bag with known distinct motion."""
    store = _store()
    T = store.types
    names = {"rc-out": ("/motor", "mavros_msgs/msg/RCOut"),
             "pressure2": ("/pressure", "sensor_msgs/msg/FluidPressure"),
             "attitude": ("/imu", "sensor_msgs/msg/Imu"),
             "battery": ("/battery", "sensor_msgs/msg/BatteryState"),
             "velocity": ("/velocity", "geometry_msgs/msg/TwistStamped")}
    if not velocity:
        del names["velocity"]
    if duplicate:
        names["velocity2"] = ("/velocity2", "geometry_msgs/msg/TwistStamped")
    plugin = StoragePlugin.MCAP if mcap else StoragePlugin.SQLITE3
    with Writer(path, version=9, storage_plugin=plugin) as writer:
        conns = {k: writer.add_connection(*pair, typestore=store) for k, pair in names.items()}
        for i in range(51):
            ns = 1_000_000_000 + i * 100_000_000
            t = i / 10
            header = T["std_msgs/msg/Header"](T["builtin_interfaces/msg/Time"](*divmod(ns - header_delay, 10**9)), frame)
            vec = T["geometry_msgs/msg/Vector3"]
            for role, connection in conns.items():
                if role.startswith("velocity"):
                    vheader = T["std_msgs/msg/Header"](header.stamp, velocity_id or frame)
                    message = T["geometry_msgs/msg/TwistStamped"](vheader, T["geometry_msgs/msg/Twist"](
                        vec(0.1 + variant * .02, 0.2, -0.3), vec(0., 0., 0.)))
                elif role == "rc-out":
                    message = _message(T, role, np.r_[t, np.full(motors, 1500 + variant)], ns)
                elif role == "pressure2":
                    message = _message(T, role, np.array([t, t, 111131.65 + variant * 10]), ns)
                elif role == "battery":
                    message = _message(T, role, np.array([t, t, 15.5]), ns)
                else:
                    # NED Euler is identically zero in the original input convention.
                    message = _message(T, role, np.array([t, .1*t if rolling else 0, 0, 0, .01, -.02, .03]), ns)
                writer.write(connection, ns, store.serialize_cdr(message, message.__msgtype__))
    return path


def convert(path, out, **kwargs):
    return import_trial(path, out, motor_count=kwargs.pop("motor_count", 6), surface_pressure_pa=101325.,
                        density_kg_m3=1000., gravity_m_s2=9.80665, velocity_frame="body_flu", **kwargs)


@pytest.mark.parametrize("mcap", [False, True])
def test_genuine_bags_inspect_convert_and_validate(tmp_path, mcap):
    bag = make_bag(tmp_path / "bag", mcap=mcap)
    info = inspect_bag(bag)
    assert not info["missing"] and not info["ambiguous"]
    assert info["candidates"]["velocity"] == ["/velocity"]
    out = tmp_path / "result"
    meta = convert(bag, out)
    assert meta["topics"]["velocity"] == "/velocity"
    assert json.loads((out / "metadata.json").read_text()) == meta
    result = validate_trial(out, 6, 3.1)
    assert result["initial_depth_m"] == pytest.approx(1.)
    real = np.genfromtxt(out / "real.csv", names=True, delimiter=",")
    assert real["surge_mps"][0] == pytest.approx(.1)
    assert real["sway_mps"][0] == pytest.approx(-.2)
    assert real["heave_mps"][0] == pytest.approx(.3)
    assert real["yaw_deg"][0] == pytest.approx(0., abs=1.e-8)
    assert real["pitch_rate_radps"][0] == pytest.approx(-.02)
    source_file = next(bag.glob("*.mcap" if mcap else "*.db3"))
    assert inspect_bag(source_file)["candidates"] == info["candidates"]
    validate_trial(out, 6, 3.1)


def test_depth_is_scored_at_the_base_origin_during_roll(tmp_path):
    src = make_bag(tmp_path / "roll", rolling=True)
    meta = convert(src, tmp_path / "results", pressure_pos_m=[0, .2, .1])
    rows = np.genfromtxt(tmp_path / "results/real.csv", names=True, delimiter=",")
    np.testing.assert_allclose(rows["depth_m"], 1. + .2*np.sin(.1*rows["t_s"]) + .1*np.cos(.1*rows["t_s"]))
    assert meta["initial_depth_m"] == pytest.approx(1.1)
    assert meta["initial_depth_reference"] == "base_link"


def test_delayed_and_incompatible_header_clocks(tmp_path):
    source = make_bag(tmp_path / "delayed", header_delay=100_000_000)
    result = convert(source, tmp_path / "converted")
    assert result["header_timing"]["velocity"]["max_offset_s"] == pytest.approx(.1)
    invalid = make_bag(tmp_path / "invalid", header_delay=3_000_000_000)
    with pytest.raises(ValueError, match="header time"):
        convert(invalid, tmp_path / "out")


def test_missing_velocity_and_duplicate_topic_require_input(tmp_path):
    missing = make_bag(tmp_path / "missing", velocity=False)
    assert inspect_bag(missing)["missing"] == ["velocity"]
    with pytest.raises(ValueError, match="velocity"):
        convert(missing, tmp_path / "none")
    assert not (tmp_path / "none").exists()
    ambiguous = make_bag(tmp_path / "ambiguous", duplicate=True)
    assert inspect_bag(ambiguous)["ambiguous"] == ["velocity"]
    with pytest.raises(ValueError, match="velocity"):
        convert(ambiguous, tmp_path / "ambiguous-out")
    convert(ambiguous, tmp_path / "selected", mapping={"velocity": "/velocity"})


def test_velocity_frame_and_motor_count_are_checked(tmp_path):
    bag = make_bag(tmp_path / "bag", motors=2, frame="dvl_sensor")
    with pytest.raises(ValueError, match="base_link"):
        convert(bag, tmp_path / "bad-frame", motor_count=2)
    good = make_bag(tmp_path / "good", motors=2)
    with pytest.raises(ValueError, match="fewer channels"):
        convert(good, tmp_path / "bad-count")
    convert(good, tmp_path / "two", motor_count=2)
    validate_trial(tmp_path / "two", 2, 3.1)
    with pytest.raises(ValueError, match="base_link"):
        import_trial(good, tmp_path / "wrong-frd", motor_count=2, surface_pressure_pa=101325.,
                     density_kg_m3=1000., gravity_m_s2=9.80665, velocity_frame="body_frd")
    frd = make_bag(tmp_path / "frd", motors=2, velocity_id="base_link_frd")
    import_trial(frd, tmp_path / "correct-frd", motor_count=2, surface_pressure_pa=101325.,
                 density_kg_m3=1000., gravity_m_s2=9.80665, velocity_frame="body_frd")


def test_real_dfki_bag_is_inspectable_and_missing_velocity_is_not_invented(tmp_path):
    bag = Path(os.environ.get("UUV_DFKI_BAGS", "")) / "random"
    if not bag.is_dir():
        pytest.skip("The external DFKI bag is not installed")
    old = read_trial(bag)
    info = inspect_bag(bag)
    assert info["missing"] == ["velocity"]
    assert {item["type"] for item in info["topics"]} == {c[1] for c in __import__("onboard_bag").CHANNELS.values()}
    assert len(old["rc-out"]) >= 2
    with pytest.raises(ValueError, match="velocity"):
        convert(bag, tmp_path / "out")


def test_dfki_replay_channels_are_preserved_with_measured_velocity(tmp_path):
    from rosbags.highlevel import AnyReader
    from onboard_bag import CHANNELS

    source = Path(os.environ.get("UUV_DFKI_BAGS", "")) / "random"
    if not source.is_dir():
        pytest.skip("The external DFKI bag is not installed")
    old = read_trial(source)
    store = _store()
    target = tmp_path / "with-velocity"
    with AnyReader([source], default_typestore=store) as reader, Writer(target, version=9) as writer:
        conns = {c.topic: writer.add_connection(c.topic, c.msgtype, typestore=store) for c in reader.connections}
        velocity = writer.add_connection("/velocity", "geometry_msgs/msg/TwistStamped", typestore=store)
        T = store.types
        vec = T["geometry_msgs/msg/Vector3"]
        for conn, ns, raw in reader.messages():
            writer.write(conns[conn.topic], ns, raw)
            if conn.topic == CHANNELS["attitude"][0]:
                header = T["std_msgs/msg/Header"](T["builtin_interfaces/msg/Time"](*divmod(ns, 10**9)), "base_link")
                sample = T["geometry_msgs/msg/TwistStamped"](header, T["geometry_msgs/msg/Twist"](
                    vec(.1, .2, .3), vec(0., 0., 0.)))
                writer.write(velocity, ns, store.serialize_cdr(sample, sample.__msgtype__))
    info = inspect_bag(target)
    assert not info["missing"]
    out = tmp_path / "out"
    convert(target, out)
    pwm = np.genfromtxt(out / "pwm.csv", names=True, delimiter=",")
    np.testing.assert_array_equal(np.column_stack([pwm[f"pwm{i}"] for i in range(1, 7)]), old["rc-out"][:, 1:])
    np.testing.assert_allclose(np.diff(pwm["t_s"]), np.diff(old["rc-out"][:, 0]), atol=1.e-10)
    real = np.genfromtxt(out / "real.csv", names=True, delimiter=",")
    assert np.isfinite(real["depth_m"]).all()


if __name__ == "__main__":
    import argparse

    cli = argparse.ArgumentParser(description="Create a synthetic ROS 2 bag for offline integration tests.")
    cli.add_argument("output", type=Path)
    cli.add_argument("--mcap", action="store_true")
    cli.add_argument("--motors", type=int, default=6)
    cli.add_argument("--variant", type=int, default=0)
    args = cli.parse_args()
    make_bag(args.output, mcap=args.mcap, motors=args.motors, variant=args.variant)
