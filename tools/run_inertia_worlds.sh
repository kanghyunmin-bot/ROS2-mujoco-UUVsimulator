#!/usr/bin/env bash
set -euo pipefail
# Run the offline synthetic inertia and matched independent-world sweeps serially.
out=$(realpath -m "${1:?New output directory required}")
cd "$(git rev-parse --show-toplevel)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
p=$PWD/.venv/bin/python
mkdir "$out"
git rev-parse HEAD > "$out/revision.txt"
git status --short > "$out/worktree.txt"
"$p" - "$out/synthetic.json" <<'PY'
import json,sys
from pathlib import Path
p=json.loads(Path('uuv_mujoco/config/sim_profiles_bluerov2.json').read_text())['bluerov2_standard']
p.update(added_mass_linear=[.3,.2,.4],added_mass_angular=[.001,.002,.001],
         profile_note="Synthetic bounded diagonal inertia only. Do not deploy.")
Path(sys.argv[1]).write_text(json.dumps({'synthetic':p},indent=2)+'\n')
PY
for backend in native cpu graph; do
  date -Is
  case "$backend" in
    native) args=(--engine mujoco --device cpu) ;;
    cpu) args=(--engine newton-mujoco --device cpu) ;;
    graph) args=(--engine newton-mujoco --device cuda --cuda-graph) ;;
  esac
  "$p" -m tools.vehicle_trial run "$out/$backend" "${args[@]}" --seconds 60 --warmup 5 --profile synthetic --profile-file "$out/synthetic.json" --scenario cycle > "$out/$backend.log" 2>&1
  tail -1 "$out/$backend.log"
  if [[ "$backend" != native ]]; then
    "$p" -m tools.vehicle_trial compare "$out/native" "$out/$backend" "$out/$backend.json" docx/validation/ut27-data/numeric-gates.json > "$out/$backend-compare.log" 2>&1
  fi
done
for n in 1 8 32; do
  date -Is
  "$p" -m tools.vehicle_worlds --output "$out/gpu-$n" --worlds "$n" --steps 2000 --graph-steps 5 --current-spread .1 >"$out/gpu-$n.log" 2>&1
  "$p" -m tools.vehicle_worlds_cpu --output "$out/cpu-$n" --worlds "$n" --steps 2000 --current-spread .1 --gpu-dir "$out/gpu-$n" > "$out/cpu-$n.log" 2>&1
  tail -1 "$out/cpu-$n.log"
done
date -Is
