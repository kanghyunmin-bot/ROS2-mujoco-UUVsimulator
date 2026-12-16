"""Read-only ROS 2 output for an independent BlueROV2 Zenoh peer."""

import argparse
from collections import deque
from contextlib import nullcontext
import time
import json
import math
import os

import numpy as np

from bridge.ros2_battery_messages import build_battery_msg
from bridge.ros2_math_rotation import rpy_deg_to_rotmat
from bridge.ros2_range_messages import build_range_msg
from bridge.ros2_twist_messages import build_twist_msg
from bridge.simulation_clock import to_nanoseconds
from sim.runtime.ros_transport import ros_transport


def _body_rotation():
    """Use the same configured A50 mounting angles as the standalone simulator."""
    angles = [float(os.getenv(f"ROS2_UUV_DVL_FRAME_{axis}_DEG", "0"))
              for axis in ("ROLL", "PITCH", "YAW")]
    if not all(map(math.isfinite, angles)):
        raise ValueError("Invalid DVL mount angle")
    return np.diag([1., -1., -1.]) @ rpy_deg_to_rotmat(*np.clip(angles, -20, 20)).T


def _stamp(ns):
    from builtin_interfaces.msg import Time
    if type(ns) is not int or ns < 0:
        raise ValueError("Expected nonnegative simulation nanoseconds")
    sec, nanosec = divmod(ns, 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


def _vector(values):
    if len(values) != 3 or not all(map(math.isfinite, values)):
        raise ValueError("Expected a finite 3-vector")
    return tuple(map(float, values))


def _messages(key, p, rotation, *, package_pressure=False):
    """Build messages from one packet only. Never hold a previous DVL lock."""
    from geometry_msgs.msg import TwistStamped
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import BatteryState, FluidPressure, Imu, Range
    from std_msgs.msg import Float32, String

    if not isinstance(p, dict):
        raise ValueError("Expected a native JSON object")
    if key == "clock":
        yield "/clock", Clock(clock=_stamp(p["sim_ns"]))
    elif key == "battery":
        yield "/battery", build_battery_msg(BatteryState, _stamp(p["sim_ns"]), estimate=p)
    elif key == "imu":
        msg = Imu()
        msg.header.stamp = _stamp(to_nanoseconds(p["capture_s"]))
        msg.header.frame_id = "imu_link"
        msg.orientation_covariance[0] = -1.0
        for v, values in [(msg.angular_velocity, p["gyro_rad_s"]),
                          (msg.linear_acceleration, p["accel_m_s2"])]:
            v.x, v.y, v.z = _vector(values)
        yield "/imu/data", msg
    elif key == "bar30":
        if math.isfinite(p["pressure_pa"]):
            yield "/bar30/pressure_pa", Float32(data=float(p["pressure_pa"]))
            if package_pressure and p["pressure_pa"] > 0 and p["capture_s"] > 0:
                ns = to_nanoseconds(p["capture_s"])
                if ns > 0:
                    msg = FluidPressure(fluid_pressure=float(p["pressure_pa"]))
                    msg.header.stamp = _stamp(ns)
                    msg.header.frame_id = "bar30_link"
                    yield "/bar30/fluid_pressure", msg
    elif key == "dvl" and p.get("valid") is True:
        stamp = _stamp(to_nanoseconds(p["capture_s"]))
        velocity = rotation @ _vector(p["velocity_frd_m_s"])
        yield "/dvl/velocity", build_twist_msg(TwistStamped, stamp, "base_link", velocity)
        if p.get("altitude_m") is not None and math.isfinite(p["altitude_m"]):
            msg = build_range_msg(Range, stamp, p["altitude_m"])
            msg.max_range = 50.0
            yield "/dvl/altitude", msg
    elif key in ("ping360", "vehicle"):
        # Keep raw returns separate from the legacy SonarEcho message type.
        if key == "ping360":
            topic = "/uuv/ping360/echo"
            fields = ("seq", "capture_s", "angle_grad", "profile")
        else:
            topic = "/uuv/vehicle"
            fields = ("seq", "monotonic_s", "connected", "system_id", "armed", "custom_mode",
                      "manual_enabled", "manual_active", "last_manual_seq", "rejected")
        yield topic, String(data=json.dumps({f: p[f] for f in fields}, allow_nan=False))


def _serve(node, session, clock, *, package_pressure=False, clock_trace=None):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import TwistStamped
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import BatteryState, FluidPressure, Imu, Range
    from std_msgs.msg import Float32, String

    rotation = _body_rotation()
    topics = {"/imu/data": Imu, "/bar30/pressure_pa": Float32, "/battery": BatteryState,
              "/dvl/velocity": TwistStamped, "/dvl/altitude": Range,
              "/uuv/ping360/echo": String, "/uuv/vehicle": String}
    if package_pressure:
        topics["/bar30/fluid_pressure"] = FluidPressure
    pubs = {topic: node.create_publisher(cls, topic, 10) for topic, cls in topics.items()}
    if package_pressure:
        def check_pressure():
            if node.count_publishers("/bar30/fluid_pressure") > 1:
                raise RuntimeError("Duplicate /bar30/fluid_pressure publisher")

        node.create_timer(.5, check_pressure)
    if clock:
        def check_clock(limit=1):
            if node.count_publishers("/clock") > limit:
                raise RuntimeError("Another /clock publisher found. Use --no-clock or a separate ROS_DOMAIN_ID.")

        rclpy.spin_once(node, timeout_sec=.3)
        check_clock(0)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        pubs["/clock"] = node.create_publisher(Clock, "/clock", qos)
        node.create_timer(.5, check_clock)

    # Keep middleware callbacks short. Only the ROS executor owns ROS publishers.
    pending = deque(maxlen=128)

    def drain():
        for _ in range(len(pending)):
            key, raw, received_ns = pending.popleft()
            try:
                packet = json.loads(raw)
                for topic, msg in _messages(key, packet, rotation, package_pressure=package_pressure):
                    pubs[topic].publish(msg)
                    if received_ns is not None:
                        clock_trace.write(f"{packet['epoch']},{packet['seq']},{packet['sim_ns']},"
                                          f"{received_ns},{time.monotonic_ns()}\n")
            except (ValueError, TypeError, KeyError, OverflowError, AssertionError, RecursionError):
                node.get_logger().warning(f"Invalid {key} packet", throttle_duration_sec=5.)

    wake = node.create_guard_condition(drain)

    def receive(sample):
        key = str(sample.key_expr).rsplit("/", 1)[-1]
        if key in {"imu", "bar30", "dvl", "battery", "ping360", "vehicle"} or (clock and key == "clock"):
            receipt = time.monotonic_ns() if clock_trace is not None and key == "clock" else None
            pending.append((key, sample.payload.to_bytes(), receipt))
            wake.trigger()

    with session.declare_subscriber("uuv/bluerov2/*", receive):
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--zenoh-port", type=int, default=7448)
    parser.add_argument("--no-clock", action="store_true", help="Leave /clock to another source")
    parser.add_argument("--package-pressure", action="store_true",
                        help="Also publish stamped absolute Bar30 pressure on /bar30/fluid_pressure")
    parser.add_argument("--clock-trace", help="New CSV of clock receipt and ROS publication on the same host")
    args = parser.parse_args()
    if args.clock_trace and args.no_clock:
        parser.error("--clock-trace requires clock publication")
    if not 1 <= args.zenoh_port <= 65535:
        parser.error("invalid Zenoh port")

    import rclpy
    from rclpy.executors import ExternalShutdownException
    import zenoh

    cfg = zenoh.Config()
    cfg.insert_json5("mode", '"client"')
    cfg.insert_json5("connect/endpoints", json.dumps([f"tcp/127.0.0.1:{args.zenoh_port}"]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    import signal

    def terminate(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    with ros_transport(True):
        # Python handles SIGINT. Avoid racing rclpy's signal thread at teardown.
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("uuv_zenoh_adapter")
        try:
            trace = open(args.clock_trace, "x", encoding="ascii") if args.clock_trace else nullcontext()
            with trace as output, zenoh.open(cfg) as session:
                if output is not None:
                    output.write("epoch,seq,sim_ns,received_ns,published_ns\n")
                _serve(node, session, not args.no_clock, package_pressure=args.package_pressure, clock_trace=output)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
