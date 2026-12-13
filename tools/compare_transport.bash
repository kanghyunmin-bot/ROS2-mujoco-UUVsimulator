#!/usr/bin/env bash
# Run from repository root on an idle Linux machine. Each trial has its own domain.
set -e
out=${1:-logs/transport/$(date +%Y%m%d-%H%M%S)}
if [[ -e "$out" ]]; then
    echo "Please use a fresh output directory" >&2
    exit 1
fi
mkdir -p "$out"
export MUJOCO_GL=egl ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-140}
if [[ -n "${UUV_ZENOH_ROUTER:-}${ZENOH_SESSION_CONFIG_URI:-}${ZENOH_ROUTER_CONFIG_URI:-}${ZENOH_CONFIG_OVERRIDE:-}" ]]; then
    echo "Run in a fresh shell without custom Zenoh config" >&2
    exit 1
fi
if ss -H -lnt 'sport = :7447' | grep -q .; then
    echo "Close the simulator or existing local Zenoh router before comparing settings" >&2
    exit 1
fi
trial() (
    local mode=$1 run=$2 cfg=$3
    local prefix_out="$out/$mode-$run-$cfg"
    local args=(--images --steps 15000)
    if [[ "$mode" == unpaced ]]; then args=(--images --unpaced --steps 20000); fi
    case "$cfg" in
        dds) export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ;;
        zenoh) export RMW_IMPLEMENTATION=rmw_zenoh_cpp ZENOH_CONFIG_OVERRIDE=transport/shared_memory/enabled=false ;;
        shm) export RMW_IMPLEMENTATION=rmw_zenoh_cpp ZENOH_CONFIG_OVERRIDE=transport/shared_memory/enabled=true ;;
    esac
    source ros2/env.bash
    timeout -k 5 60 "$env_dir/bin/python" tools/benchmark_transport.py "$prefix_out" "${args[@]}" \
        >"$prefix_out.log" 2>&1 || { tail -15 "$prefix_out.log" >&2; exit 1; }
    echo "Completed $prefix_out"
)
for mode in paced unpaced; do
    run=0
    for order in "dds zenoh shm" "shm dds zenoh" "zenoh shm dds" "dds shm zenoh" "zenoh dds shm" "shm zenoh dds"; do
        run=$((run+1))
        for cfg in $order; do
            export ROS_DOMAIN_ID=$((ROS_DOMAIN_ID+1))
            trial "$mode" "$run" "$cfg"
        done
        if [[ "$mode" == unpaced && "$run" == 3 ]]; then break; fi
    done
done
"${SIM_ENV:-.venv}/bin/python" tools/benchmark_transport.py --summarize "$out"
