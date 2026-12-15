#!/usr/bin/env bash
# Run one committed revision in a new directory. This contacts only the local station.
set -euo pipefail
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
repo=$(git rev-parse --show-toplevel)
p=$repo/.venv/bin/python
dest=$(realpath -m "${1:?New result directory required}")
engine=${2:-newton-mujoco}
seconds=${3:-600}
profile=${4:-bluerov2_cfd}
device=${STATION_DEVICE:-cpu}
[[ $device == cpu || $device == cuda ]] || exit 2
graph=${STATION_GRAPH:-}
if [[ -z $graph ]]; then
    if [[ $device == cuda ]]; then graph=1; else graph=0; fi
fi
[[ $graph == 0 || $graph == 1 ]] || exit 2
if [[ $device == cuda && $engine != newton-mujoco ]] || [[ $device == cpu && $graph == 1 ]]; then
    echo "Incompatible station engine, device or CUDA Graph selection" >&2
    exit 2
fi
graph_flag=--no-cuda-graph
if [[ $graph == 1 ]]; then graph_flag=--cuda-graph; fi
device_args=(--device "$device" "$graph_flag")
[[ $seconds =~ ^[1-9][0-9]*$ ]] || exit 2
[[ ${STATION_DYNAMIC:-0} == 0 || ${STATION_DYNAMIC:-0} == 1 ]] || exit 2
if ss -lntu | grep -E ':(8765|8766|7550|9106|9107|14642) ' >/dev/null; then
    echo "Station ports already in use" >&2
    exit 2
fi
mkdir "$dest"
cd "$dest"
git -C "$repo" rev-parse --verify "${REV:-HEAD}^{commit}" > revision.txt
git -C "$repo" archive "$(cat revision.txt)" | tar -xf -
mkdir -p logs
unset PYTHONPATH
export UUV_STEP_TRACE="$dest/steps.bin"
date -Is > start.txt
# Keep the unattended benchmark display-free, including archived revisions before --viewer.
view_args=()
if [[ -f uuv_mujoco/station_viewer.py ]]; then view_args=(--viewer none); fi
"$p" -m uuv_mujoco.viser_app --engine "$engine" --profile "$profile" "${device_args[@]}" "${view_args[@]}" > station.log 2>&1 &
pid=$!
echo "$pid" > station.pid
finish() {
    if kill -0 "$pid" 2>/dev/null; then kill -TERM "$pid" || true; fi
    wait "$pid" || true
    if [[ -n ${monitor:-} ]]; then wait "$monitor" || true; fi
    date -Is > finish.txt
}
trap finish EXIT
"$p" -m tools.station_resources "$pid" > resources.jsonl 2> resources.err &
monitor=$!
attempts=100
if [[ $device == cuda ]]; then attempts=240; fi
for ((attempt=1; attempt<=attempts; attempt++)); do
    kill -0 "$pid" || { tail -20 station.log; exit 3; }
    if [[ $(curl --noproxy '*' --max-time 1 -fsS http://127.0.0.1:8765/health 2>/dev/null) == uuv-sim-station ]]; then
        date -Is > health.txt
        break
    fi
    sleep .5
done
test -s health.txt
rc=0
if [[ ${STATION_DYNAMIC:-0} == 1 ]]; then
    "$p" -m tools.check_station --dynamic --sensors --engine "$engine" "${device_args[@]}" --physics-log station.log --seconds "$seconds" --report station.json > sticks.log 2>&1 || rc=$?
else
    "$p" -m tools.check_station --motion --sensors --engine "$engine" "${device_args[@]}" --physics-log station.log --seconds "$((seconds+10))" --report station.json > sticks.log 2>&1 || rc=$?
fi
if [[ ${STATION_DYNAMIC:-0} == 1 ]]; then
    if (( rc != 0 )); then exit "$rc"; fi
    warmup=$("$p" -c 'import json, os, struct, sys, time
with open("station.json") as report:
    start = json.load(report)["dynamic"]["start_monotonic_s"]
end = start + float(sys.argv[2])
deadline = time.monotonic() + 3.
while True:
    with open(sys.argv[1], "rb") as trace:
        first_started = struct.unpack("=4d", trace.read(32))[1]
        size = os.fstat(trace.fileno()).st_size
        trace.seek(size - 32)
        last_finished = struct.unpack("=4d", trace.read(32))[2]
    if last_finished >= end:
        break
    if time.monotonic() >= deadline:
        raise RuntimeError("Dynamic interval is not complete in the step trace")
    time.sleep(.05)
print(start - first_started)' "$UUV_STEP_TRACE" "$seconds")
    "$p" tools/step_report.py "$UUV_STEP_TRACE" --seconds "$seconds" --warmup "$warmup" > timing.json
else
    "$p" tools/step_report.py "$UUV_STEP_TRACE" --seconds "$seconds" --warmup 5 > timing.json
fi
head -18 timing.json
exit "$rc"
