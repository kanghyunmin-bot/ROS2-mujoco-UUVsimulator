#!/usr/bin/env bash
# Container entrypoint. The Humble application overlay stays read-only.
set -e
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 FASTRTPS_DEFAULT_PROFILES_FILE=/py/peers.xml ROS_LOG_DIR=/tmp/logs PYTHONDONTWRITEBYTECODE=1
cd /workspace/rospkg
pids=()
overlay=()
if [[ $UUV_SITL_TICK_CLOCK == 1 ]]; then
    overlay=(--params-file /proj/ros2/config/mavros_sitl_boot.yaml)
fi
stop() { kill -INT "${pids[@]}" 2>/dev/null || true; sleep .3; kill -TERM "${pids[@]}" 2>/dev/null || true; }
trap stop EXIT
PYTHONPATH=/zenoh-lib:/proj/uuv_mujoco:$PYTHONPATH python3 -u /proj/ros2/zenoh_adapter.py --package-pressure --clock-trace /out/clock.csv > /out/adapter.log 2>&1 &
pids+=($!)
/opt/ros/humble/lib/mavros/mavros_node \
    --ros-args -r __ns:=/mavros -p fcu_url:="udp://127.0.0.1:15620@127.0.0.1:15629" \
    --params-file src/kmu26_auv/config/mavros_sim_pluginlists.yaml \
    --params-file /opt/ros/humble/share/mavros/launch/apm_config.yaml \
    --params-file src/kmu26_auv/config/mavros_sim_time.yaml \
    "${overlay[@]}" \
    -r /mavros/imu/data_raw:=/uuv_mujoco/mavros_fcu_passthrough/imu/data_raw \
    -r /mavros/imu/static_pressure:=/uuv_mujoco/mavros_fcu_passthrough/imu/static_pressure > /out/mavros.log 2>&1 &
pids+=($!)
source /workspace/rospkg/install/local_setup.bash
build/hit25_auv_ros2/pressure_to_depth_pose \
    --ros-args \
    -r /mavros/imu/static_pressure:=/bar30/fluid_pressure -p use_sim_time:=true &
pids+=($!)
build/hit25_auv_ros2/dvl_to_twist_bridge \
    --ros-args -p use_sim_time:=true &
pids+=($!)
build/robot_localization/ekf_node \
    --ros-args -r __node:=ekf_filter_node \
    --params-file src/kmu26_auv/config/auv_ekf.yaml -p use_sim_time:=true &
pids+=($!)
/opt/ros/humble/lib/tf2_ros/static_transform_publisher --x 0 --y 0 --z -0.15 --roll 3.141592653589793 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id dvl_link \
    --ros-args -r __node:=dvl_static_tf -p use_sim_time:=true &
pids+=($!)
/opt/ros/humble/lib/tf2_ros/static_transform_publisher --x -0.15 --y 0.04 --z 0.0925 --frame-id base_link --child-frame-id bar30_link \
    --ros-args -r __node:=pressure_static_tf -p use_sim_time:=true &
pids+=($!)
build/hit25_auv_ros2/joy2mavros \
    --ros-args -p use_sim_time:=true > /out/joy.log 2>&1 &
pids+=($!)
PYTHONPATH=/proj/tools:/proj/ros2:$PYTHONPATH python3 -u /py/stimulus.py --trace --output /out/live.json \
  --duration "$1" > /out/monitor.log 2>&1 &
observer=$!
sleep 1.5
build/auv_dvl_a50/auv_dvl_a50_sensor \
    --ros-args -p dvl_ip_address:=127.0.0.1 -p use_sim_time:=true -p configure_acoustic_on_startup:=false &
pids+=($!)
wait "$observer"
for pid in "${pids[@]}"; do kill -0 "$pid"; done
