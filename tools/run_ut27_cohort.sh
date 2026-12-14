#!/usr/bin/env bash
# Run one offline UT27 cohort in a fresh directory. No hardware or FCU connection.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
p=.venv/bin/python
root=$(realpath -m "${1:?Specify an evidence directory}")
name=${2:?Choose components, parity-final, physics, worlds or external}
case "$name" in components|parity-final|physics|worlds|external) ;; *) exit 2 ;; esac
out=$root/$name
mkdir -p "$root"
mkdir "$out"
git rev-parse HEAD > "$out/revision.txt"
git status --short > "$out/worktree.txt"
record() {
    local label=$1 rc=0
    shift
    echo "$(date -Is) $label"
    nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,temperature.gpu --format=csv -lms 500 > "$out/$label-gpu.csv" &
    local monitor=$!
    trap 'kill "$monitor" 2>/dev/null || true' EXIT
    /usr/bin/time -v -o "$out/$label-time.txt" "$@" > "$out/$label.log" 2>&1 || rc=$?
    kill "$monitor" 2>/dev/null || true
    wait "$monitor" || true
    trap - EXIT
    if ((rc)); then tail -12 "$out/$label.log" >&2; return "$rc"; fi
}
case "$name" in
components)
    record motor "$p" -m tools.check_device_motors "$out/motor"
    for device in cuda:0 cpu; do
        record "hull-$device" "$p" -m tools.check_device_hull --device "$device" --output "$out/hull-$device.json"
        record "seals-$device" "$p" -m tools.check_device_displacement "$out/seals-$device" --device "$device"
    done
    ;;
physics|parity-final)
    scenarios=(cycle-10)
    modes=(native cpu graph plain)
    if [[ $name == parity-final ]]; then
        scenarios=(cycle-60 decay-3 rest-3 partial-3 entry-3 floor-3)
        modes=(native cpu graph)
    fi
    for scenario in "${scenarios[@]}"; do
        prefix=
        if [[ $name == parity-final ]]; then prefix=$scenario-; fi
        for mode in "${modes[@]}"; do
            spec=(--engine newton-mujoco)
            case "$mode" in
                native) spec=(--engine mujoco) ;;
                graph) spec+=(--device cuda --cuda-graph) ;;
                plain) spec+=(--device cuda --no-cuda-graph) ;;
            esac
            label=$prefix$mode
            record "$label" "$p" -m tools.vehicle_trial run "$out/$label" "${spec[@]}" \
                --seconds "${scenario##*-}" --scenario "${scenario%-*}"
            if [[ $mode != native ]]; then
                "$p" -m tools.vehicle_trial compare "$out/${prefix}native" "$out/$label" "$out/$label.json" \
                    docx/validation/ut27-data/numeric-gates.json > "$out/$label-compare.log"
            fi
        done
    done
    ;;
worlds)
    limit=${MAX_WORLDS:-512}
    [[ $limit =~ ^[1-9][0-9]*$ ]] || exit 2
    for count in 1 8 32 64 128 256 512 1024 2048 4096 8192 16384 32768; do
        if ((count > limit)); then break; fi
        record "w$count" "$p" -m tools.vehicle_worlds --worlds "$count" --steps 2000 --output "$out/w$count"
    done
    for count in 1 32; do
        for length in 2 5 0; do
            spec=(--graph-steps "$length")
            if ((length == 0)); then spec=(--no-cuda-graph); fi
            label=w$count-g$length
            record "$label" "$p" -m tools.vehicle_worlds --worlds "$count" --steps 2000 "${spec[@]}" --output "$out/$label"
        done
    done
    ;;
external)
    for i in 1 2 3; do
        for phase in prepare stonefish gazebo isaac score; do
            record "$phase-$i" bash tools/wrench_replay/feedback.sh "$phase" "$out/replay-$i"
        done
    done
    ;;
esac
