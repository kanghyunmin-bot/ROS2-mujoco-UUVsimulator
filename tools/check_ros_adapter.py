"""Subscribe to a separate BlueROV2 ROS 2 adapter on an isolated domain."""

import json
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TwistStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, Imu, Range
from std_msgs.msg import Float32, String


TOPICS = {
    "/clock": Clock, "/imu/data": Imu, "/bar30/pressure_pa": Float32,
    "/battery": BatteryState, "/dvl/velocity": TwistStamped, "/dvl/altitude": Range,
    "/uuv/ping360/echo": String, "/uuv/vehicle": String,
}


def verify(node):
    latest = {}
    counts = dict.fromkeys(TOPICS, 0)

    def record(topic, msg):
        if topic == "/clock" and topic in latest:
            old = latest[topic].clock
            if (msg.clock.sec, msg.clock.nanosec) <= (old.sec, old.nanosec):
                raise RuntimeError("Non-increasing ROS clock")
        latest[topic] = msg
        counts[topic] += 1

    for topic, kind in TOPICS.items():
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT) if topic == "/clock" else 10
        node.create_subscription(kind, topic, lambda msg, t=topic: record(t, msg), qos)
    start = time.monotonic()
    while time.monotonic() - start < 12:
        rclpy.spin_once(node, timeout_sec=.1)
        if time.monotonic() - start > 4 and min(counts.values()) >= 2:
            break
    print("ROS 2 packets", counts, flush=True)
    if min(counts.values()) < 2 or node.count_publishers("/clock") != 1:
        raise RuntimeError("Missing ROS topic or ambiguous clock")
    vehicle = json.loads(latest["/uuv/vehicle"].data)
    echo = json.loads(latest["/uuv/ping360/echo"].data)
    pack = latest["/battery"]
    if not (vehicle["connected"] and vehicle["armed"] is False and echo["profile"]
            and latest["/imu/data"].orientation_covariance[0] == -1
            and latest["/dvl/velocity"].header.frame_id == "base_link"
            and latest["/dvl/altitude"].range > 0 and latest["/bar30/pressure_pa"].data > 0
            and pack.present and pack.voltage > 0 and pack.current <= 0):
        raise RuntimeError("Unexpected ROS state in the unarmed pool test")


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("uuv_adapter_check")
    try:
        verify(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
