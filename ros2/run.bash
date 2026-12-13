#!/usr/bin/env bash
# Source ROS only when this entry point is requested.
set -e
cd "$(dirname "$0")/.."
source ros2/env.bash
exec "$env_dir/bin/python" uuv_mujoco/run_uuv_mujoco.py --ros2 "$@"
