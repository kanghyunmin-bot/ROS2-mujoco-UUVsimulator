#!/usr/bin/env bash
# Source ROS only when this entry point is requested.
set -e
cd "$(dirname "$0")/.."
env_dir="${SIM_ENV:-.venv}"
if [[ -z "${ROS_DISTRO:-}" ]]; then
    source /opt/ros/jazzy/setup.bash
fi
if [[ -f ros2/install/local_setup.bash ]]; then
    source ros2/install/local_setup.bash
fi
# Optional per-environment overlay for machines without system mavros_msgs.
overlay="$env_dir/ros-pkgs/extracted/opt/ros/$ROS_DISTRO"
if [[ -d "$overlay" ]]; then
    prefix="$(realpath "$overlay")"
    pyver=$("$env_dir/bin/python" -c 'import sys; print("%s.%s" % sys.version_info[:2])')
    export AMENT_PREFIX_PATH="$prefix:${AMENT_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
    export PYTHONPATH="$prefix/lib/python$pyver/site-packages:${PYTHONPATH:-}"
fi
exec "$env_dir/bin/python" uuv_mujoco/run_uuv_mujoco.py --ros2 "$@"
