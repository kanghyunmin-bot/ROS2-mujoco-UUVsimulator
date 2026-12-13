#!/usr/bin/env bash
# Start only the ROS adapter. The native simulator runs independently.
set -e
cd "$(dirname "$0")/.."
source ros2/env.bash
export PYTHONPATH="$PWD/uuv_mujoco:${PYTHONPATH:-}"
exec "$env_dir/bin/python" ros2/zenoh_adapter.py "$@"
