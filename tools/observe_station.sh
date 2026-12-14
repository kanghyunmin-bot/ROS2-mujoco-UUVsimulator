#!/usr/bin/env bash
# Fixed-revision, passive instrumentation of the managed local station.
set -euo pipefail
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
repo=$(git rev-parse --show-toplevel)
p=$repo/.venv/bin/python
dest=$(realpath -m "${1:?New result directory required}")
seconds=${2:-600}
[[ $seconds =~ ^[1-9][0-9]*$ ]] || exit 2
if ss -lntu | grep -E ':(8765|8766|7550|9106|9107|14642) ' >/dev/null; then
    echo "Station ports already in use" >&2
    exit 2
fi
mkdir "$dest"
git -C "$repo" rev-parse --verify '3e5b9f4^{commit}' > "$dest/revision.txt"
git -C "$repo" archive "$(cat "$dest/revision.txt")" | tar -xf - -C "$dest"
mkdir "$dest/harness"
cp "$repo/tools/observe_station.py" "$repo/tools/observe_station.sh" "$dest/harness/"
sha256sum "$dest/harness/observe_station.py" "$dest/harness/observe_station.sh" > "$dest/harness/sha256.txt"
cd "$dest"
mkdir -p logs
unset PYTHONPATH
export UUV_STEP_TRACE="$dest/steps.bin"
date -Is > start.txt
"$p" -m uuv_mujoco.viser_app --engine newton-mujoco --device cuda --no-cuda-graph --profile bluerov2_cfd > station.log 2>&1 &
pid=$!
echo "$pid" > station.pid
monitor=
finish() {
    rc=$?
    trap - EXIT
    if kill -0 "$pid" 2>/dev/null; then kill -TERM "$pid" || true; fi
    wait "$pid" || true
    if [[ -n $monitor ]]; then wait "$monitor" || true; fi
    date -Is > finish.txt
    exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$p" -m tools.station_resources "$pid" > resources.jsonl 2> resources.err &
monitor=$!
"$p" "$dest/harness/observe_station.py" "$dest" --pid "$pid" --seconds "$seconds" --warmup 5 > observer.log 2>&1
