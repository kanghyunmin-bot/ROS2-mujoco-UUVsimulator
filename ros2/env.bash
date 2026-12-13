# Source from the repository root in ROS 2 client shells.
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
    export LD_LIBRARY_PATH="$prefix/lib:$prefix/opt/zenoh_cpp_vendor/lib:${LD_LIBRARY_PATH:-}"
    export PYTHONPATH="$prefix/lib/python$pyver/site-packages:${PYTHONPATH:-}"
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}"

# Local Zenoh peers need SHM enabled on both ends. Leave custom configurations
# intact and avoid reserving multiple 48 MiB pools on small container mounts.
if [[ "$RMW_IMPLEMENTATION" == rmw_zenoh_cpp && -z "${ZENOH_CONFIG_OVERRIDE:-}" &&
      -z "${ZENOH_SESSION_CONFIG_URI:-}" && -z "${ZENOH_ROUTER_CONFIG_URI:-}" &&
      "${UUV_ZENOH_ROUTER:-}" != external && -w /dev/shm ]]; then
    if LC_ALL=C df -Pk /dev/shm | awk 'NR==2 { ok=($4 >= 262144) } END {exit !ok}'; then
        export ZENOH_CONFIG_OVERRIDE='transport/shared_memory/enabled=true'
    fi
fi
