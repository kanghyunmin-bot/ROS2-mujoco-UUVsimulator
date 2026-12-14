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
[[ $seconds =~ ^[1-9][0-9]*$ ]] || exit 2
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
"$p" -m uuv_mujoco.viser_app --engine "$engine" --profile "$profile" > station.log 2>&1 &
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
for attempt in {1..100}; do
    kill -0 "$pid" || { tail -20 station.log; exit 3; }
    if [[ $(curl --noproxy '*' --max-time 1 -fsS http://127.0.0.1:8765/health 2>/dev/null) == uuv-sim-station ]]; then
        date -Is > health.txt
        break
    fi
    sleep .5
done
test -s health.txt
rc=0
"$p" -m tools.check_station --motion --sensors --engine "$engine" --seconds "$((seconds+10))" --report station.json > sticks.log 2>&1 || rc=$?
"$p" tools/step_report.py "$UUV_STEP_TRACE" --seconds "$seconds" --warmup 5 > timing.json
head -18 timing.json
exit "$rc"
