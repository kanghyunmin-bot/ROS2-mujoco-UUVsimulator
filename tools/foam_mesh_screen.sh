#!/usr/bin/env bash
# Fixed geometry, low-memory sequential grid screening. No flow solve.
set -u -o pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
out=$(realpath -m "${1:?New output directory required}")
surface=$(realpath "${2:?Fixed candidate STL required}") || exit 2
if [[ -e "$out" || -e "$out.prepare.log" ]]; then echo "Result path already exists" >&2; exit 2; fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
cd "$repo" || exit 2
if [[ -n ${FOAM_ENV:-} ]]; then source "$FOAM_ENV" || exit 2; fi
if [[ -n ${FOAM_DIST:-} && -d "$FOAM_DIST/lib/dummy" ]]; then
    export LD_LIBRARY_PATH="$FOAM_DIST/lib/dummy:${LD_LIBRARY_PATH:-}"
fi
.venv/bin/python tools/foam_mesh_screen.py "$out" --surface "$surface" > "$out.prepare.log" 2>&1 || exit $?
failed=0
for level in 1 2 3; do
    case_dir="$out/level-$level"
    printf 'level %s started %s\n' "$level" "$(date -Is)" | tee -a "$out/run.log"
    (cd "$case_dir" && timeout 180s blockMesh > blockMesh.log 2>&1)
    result=$?
    printf '%s\n' "$result" > "$case_dir/blockMesh.exit"
    if ((result != 0)); then failed=1; continue; fi
    (cd "$case_dir" && timeout 180s snappyHexMesh -overwrite > snappyHexMesh.log 2>&1)
    result=$?
    printf '%s\n' "$result" > "$case_dir/snappyHexMesh.exit"
    if ((result != 0)); then failed=1; continue; fi
    (cd "$case_dir" && timeout 180s checkMesh -allTopology -allGeometry > checkMesh.log 2>&1)
    result=$?
    printf '%s\n' "$result" > "$case_dir/checkMesh.exit"
    if ((result != 0)) || ! grep -q 'Mesh OK\.' "$case_dir/checkMesh.log"; then failed=1; fi
    # Independently count connected components in the exported hull patch
    # before accepting preservation of the four source components.
    .venv/bin/python - "$case_dir" > "$case_dir/components.log" <<'PYTHON' || failed=1
from pathlib import Path
import sys
from tools.foam_patch_components import hull_components
counts, edges = hull_components(Path(sys.argv[1]))
print(counts, edges)
if len(counts) != 4 or set(edges) != {2}:
    raise SystemExit("Hull connectivity failed")
PYTHON
    printf 'level %s finished %s checkMesh_exit=%s\n' "$level" "$(date -Is)" "$result" | tee -a "$out/run.log"
done
printf '%s\n' "$failed" > "$out/screen.exit"
exit "$failed"
