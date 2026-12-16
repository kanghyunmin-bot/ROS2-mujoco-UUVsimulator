"""Passively record ROS 2 BlueROV2 package topics and graph metadata.

The duration is wall time. Message timestamps are preserved as integer simulation
nanoseconds. RC override has no header, so its timestamp is the latest observed
/clock value, or zero if no clock was received yet. The last odometry field
indicates whether every element of both 6 by 6 covariance matrices was finite.
"""

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import time


def stamp_ns(stamp):
    """Convert a ROS time message to integer nanoseconds without changing its value."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def vector(value):
    return [float(value.x), float(value.y), float(value.z)]


def quaternion(value):
    return vector(value) + [float(value.w)]


def message_rows(topic, message, last_clock_ns=0):
    """Convert one message to the rows used by existing compatibility records."""
    if topic == "/tf_static":
        return [[t.header.frame_id, t.child_frame_id, vector(t.transform.translation),
                 quaternion(t.transform.rotation)] for t in message.transforms]
    if topic == "/bar30/pressure_pa":
        return [[float(message.data)]]
    if topic == "/clock":
        return [[stamp_ns(message.clock)]]
    if topic == "/mavros/rc/override":
        return [[last_clock_ns, [int(channel) for channel in message.channels]]]

    row = [stamp_ns(message.header.stamp), message.header.frame_id]
    if topic == "/dvl/velocity":
        row.append(vector(message.twist.linear))
    elif topic == "/mavros/state":
        row.extend([bool(message.connected), bool(message.armed), message.mode, int(message.system_status)])
    elif topic == "/mavros/rc/out":
        row.append([int(channel) for channel in message.channels])
    elif topic == "/dvl/data":
        row.extend([vector(message.velocity), bool(message.velocity_valid), float(message.altitude), float(message.fom)])
    elif topic == "/dvl/twist":
        row.append(vector(message.twist.twist.linear))
    elif topic == "/depth/pose":
        row.append(float(message.pose.pose.position.z))
    elif topic == "/bar30/fluid_pressure":
        row.append(float(message.fluid_pressure))
    elif topic == "/odometry/filtered":
        row.extend([vector(message.pose.pose.position), vector(message.twist.twist.linear), message.child_frame_id,
                    quaternion(message.pose.pose.orientation), [float(x) for x in message.pose.covariance[::7]],
                    [float(x) for x in message.twist.covariance[::7]], vector(message.twist.twist.angular),
                    all(len(matrix) == 36 and all(map(math.isfinite, matrix))
                        for matrix in (message.pose.covariance, message.twist.covariance))])
    elif topic in ("/imu/data", "/mavros/imu/data", "/mavros/imu/data_raw"):
        row.extend([vector(message.angular_velocity), quaternion(message.orientation),
                    [float(x) for x in message.orientation_covariance[::4]]])
    else:
        raise ValueError(f"Unknown topic {topic}")
    return [row]


def main():
    observe()


def observe(*, stimulus=None):
    """Record observations. Only the separate local SITL harness supplies a stimulus."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, required=True, help="Observation duration in wall seconds")
    parser.add_argument("--output", type=Path, required=True, help="New JSON output file")
    parser.add_argument("--trace", action="store_true",
                        help="Also record receipt times, FCU attitude clocks and Ping360 metadata")
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("duration must be finite and positive")
    if args.output.exists():
        parser.error("output already exists")

    import rclpy
    from auv_dvl_a50_msg.msg import DVL
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped, TwistWithCovarianceStamped
    from mavros_msgs.msg import OverrideRCIn, RCOut, State
    from nav_msgs.msg import Odometry
    from rclpy.impl.implementation_singleton import rclpy_implementation
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import FluidPressure, Imu
    from std_msgs.msg import Float32
    from tf2_msgs.msg import TFMessage

    streams = {"/clock": Clock, "/bar30/pressure_pa": Float32, "/dvl/velocity": TwistStamped,
               "/imu/data": Imu, "/dvl/data": DVL, "/bar30/fluid_pressure": FluidPressure,
               "/mavros/imu/data_raw": Imu, "/mavros/imu/data": Imu,
               "/dvl/twist": TwistWithCovarianceStamped, "/depth/pose": PoseWithCovarianceStamped,
               "/odometry/filtered": Odometry, "/tf_static": TFMessage, "/mavros/state": State,
               "/mavros/rc/out": RCOut, "/mavros/rc/override": OverrideRCIn}
    if args.trace:
        from mavros_msgs.msg import Mavlink
        from std_msgs.msg import String
        streams.update({"/uas1/mavlink_source": Mavlink, "/uuv/ping360/echo": String})
    arrivals = defaultdict(list)
    rows = defaultdict(list)
    rclpy.init(args=[])
    node = rclpy.create_node("compatibility_observer")
    subscriptions = []
    try:
        drive = stimulus(node) if stimulus is not None else None

        def receive(topic, message):
            clock = rows["/clock"][-1][0] if rows["/clock"] else 0
            if args.trace:
                now = time.monotonic_ns()
                if topic == "/uas1/mavlink_source":
                    if message.msgid in (30, 31) and message.payload64:
                        rows[topic].append([now, int(message.msgid), int(message.payload64[0]) & 0xffffffff, clock])
                    return
                if topic == "/uuv/ping360/echo":
                    ping = json.loads(message.data)
                    rows[topic].append([round(ping["capture_s"] * 1e9), ping["seq"],
                                        ping["angle_grad"], len(ping["profile"])])
                    return
                arrivals[topic].append(now)
            rows[topic].extend(message_rows(topic, message, clock))

        for topic, message_type in streams.items():
            qos = (QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
                   if topic == "/tf_static" else qos_profile_sensor_data)
            if args.trace and topic != "/tf_static":
                qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            subscriptions.append(node.create_subscription(message_type, topic,
                                                          lambda message, key=topic: receive(key, message), qos))
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., end - time.monotonic())))
            if drive is not None:
                drive(rows)
        publishers = {key: node.get_publishers_info_by_topic(key) for key in streams}
        data = {key: rows[key] for key in streams}
        try:
            ekf = node.get_subscriber_names_and_types_by_node("ekf_filter_node", "/")
        except rclpy_implementation.NodeNameNonExistentError:
            ekf = None
        result = dict(data=data,
                      publishers={key: [(x.node_name, x.topic_type) for x in value]
                                  for key, value in publishers.items()},
                      subs={key: [(x.node_name, x.topic_type) for x in node.get_subscriptions_info_by_topic(key)]
                            for key in streams},
                      qos={key: [str(x.qos_profile) for x in value] for key, value in publishers.items()},
                      ekf=ekf,
                      timestamp_notes={"/mavros/rc/override": "latest observed /clock, or zero before /clock"})
        if args.trace:
            result["receipt_ns"] = arrivals
        with args.output.open("x", encoding="utf-8") as output:
            json.dump(result, output)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
