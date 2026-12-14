"""ROS2 bridge CLI options for the UUV MuJoCo runner."""

from __future__ import annotations

import argparse

from physics.engines import ENGINES
from .cli_common import env_float
from .env import env_flag
from sim.contracts.ground_truth import (
    UNSAFE_LEGACY_GROUND_TRUTH_ODOMETRY_FILTERED_CLI,
    UNSAFE_LEGACY_GROUND_TRUTH_ODOMETRY_FILTERED_ENV,
)


def add_ros2_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--engine", choices=ENGINES, help=(
        "Default: newton-mujoco for the standard pool with external loads. "
        "Direct ROS, replay, other scenes and built-in fluid use mujoco. "
        "Use newton for the legacy semi-implicit solver."
    ))
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu",
                        help="Run physics on CPU or on the first visible CUDA device with Newton/MJWarp")
    parser.add_argument("--cuda-graph", action=argparse.BooleanOptionalAction, default=None,
                        help="Replay one causal step at a time. Enabled by default on CUDA")
    parser.add_argument("--zenoh", action="store_true", help="Native modeled sensor stream on loopback")
    parser.add_argument("--zenoh-port", type=int, default=7448)
    parser.add_argument(
        "--ros2",
        action="store_true",
        help="Enable ROS2 transport topics (/cmd_vel as TwistStamped, /imu/data, /dvl/*)",
    )
    compat = parser.add_mutually_exclusive_group()
    compat.add_argument(
        "--ros2-mavros-compat", action="store_true",
        help="Enable the legacy simulator /mavros topics and services (requires mavros_msgs)",
    )
    compat.add_argument(
        "--ros2-real-pkg-compat",
        action="store_true",
        help="Keep the raw sensor interface for an external MAVROS node.",
    )
    parser.add_argument(
        UNSAFE_LEGACY_GROUND_TRUTH_ODOMETRY_FILTERED_CLI,
        action=argparse.BooleanOptionalAction,
        default=env_flag(
            UNSAFE_LEGACY_GROUND_TRUTH_ODOMETRY_FILTERED_ENV,
            False,
        ),
        help=(
            "UNSAFE legacy compatibility only: publish exact MuJoCo state on "
            "/odometry/filtered. Disabled by default and forbidden with "
            "--ros2-real-pkg-compat. Never use for estimation, control, or metrics. "
            f"Environment: {UNSAFE_LEGACY_GROUND_TRUTH_ODOMETRY_FILTERED_ENV}=1."
        ),
    )
    parser.add_argument(
        "--ros2-images",
        action="store_true",
        help="Publish stereo_left/stereo_right MuJoCo camera frames as ROS2 Image topics",
    )
    parser.add_argument(
        "--ros2-image-width",
        type=int,
        default=1280,
        help="Stereo image width for ROS2 image topics",
    )
    parser.add_argument(
        "--ros2-image-height",
        type=int,
        default=720,
        help="Stereo image height for ROS2 image topics",
    )
    parser.add_argument(
        "--ros2-sensor-hz",
        type=float,
        default=env_float("UUV_ROS2_SENSOR_HZ", 60.0),
        help="ROS2 IMU/DVL publish rate (Hz)",
    )
    parser.add_argument(
        "--ros2-image-hz",
        type=float,
        default=30.0,
        help="ROS2 stereo image publish rate (Hz)",
    )
    parser.add_argument(
        "--ros2-camera-calib-left",
        type=str,
        default="",
        help="Path to left camera calibration YAML (camera_info format)",
    )
    parser.add_argument(
        "--ros2-camera-calib-right",
        type=str,
        default="",
        help="Path to right camera calibration YAML (camera_info format)",
    )
